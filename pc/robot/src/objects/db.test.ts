// Tests for db.ts: boxes saved for two snapshots come back as one object, placed by the
// outline map's correction exactly once. Run with `npm test`.
import { test } from "node:test";
import assert from "node:assert/strict";
import { mkdtempSync, rmSync } from "node:fs";
import os from "node:os";
import path from "node:path";
import { noFirmware, storeWithSnapshots } from "../test_store.ts";
import { corrected, NO_CORRECTION, type Planar } from "../correction.ts";
import { objectsAt, pageObjects, saveRun } from "./db.ts";
import type { OutlineMaps } from "../maps/outline/index.ts";
import type { CellMaps, CellMapView } from "../maps/cell_map.ts";
import { COLUMN } from "../snapshot.ts";

// An outline map that gives every snapshot the same correction.
const outlinesWith = (c: Planar, sequences: number[]): Pick<OutlineMaps, "at"> => ({
  at: async () => ({ bands: [], correction: c, robot: null, path: [], snapshots: sequences.map(sequence => ({ sequence, x: 0, y: 0, correction: c })) }),
});

// No cell map; and one whose 60 x 60 window round the origin is all blocked.
const NO_MAP: Pick<CellMaps, "viewAtSnapshot"> = { viewAtSnapshot: async () => null };
const allBlocked: CellMapView = { originX: -30, originY: -30, cellsX: 60, cellsY: 60, cells: Buffer.alloc(0),
                                  columns: new Array(3600).fill(COLUMN.BLOCKED), confidence: [], tiles: [], seen: Buffer.alloc(4) };
const BLOCKED_MAP: Pick<CellMaps, "viewAtSnapshot"> = { viewAtSnapshot: async () => ({ view: allBlocked, pose: null, path: null }) };

test("boxes of two snapshots: one object, by the outline map's correction applied once; the page gets the boxes too", { skip: noFirmware }, async () => {
  const directory = mkdtempSync(path.join(os.tmpdir(), "objects-db-"));
  const { store, boot } = await storeWithSnapshots(directory);
  try {
    const posed = (await store.query(`SELECT sequence FROM snapshots WHERE boot_id = '${boot.id}' AND x IS NOT NULL ORDER BY sequence LIMIT 2`))
      .map(r => Number(r.sequence));
    assert.equal(posed.length, 2, "the test needs two snapshots with a pose");
    const box = { label: "chair" as const, bbox: [300, 400, 617, 600] as [number, number, number, number], confidence: 80 };
    for (const sequence of posed) {
      await saveRun(store, { boot: boot.id, sequence, atMs: 0, model: "test", promptVersion: 7, thinking: false, reasoningBudget: null,
                             seconds: 1, turns: 1, result: "ok", why: null, transcript: null }, [box]);
    }
    const plain = await objectsAt(store, outlinesWith(NO_CORRECTION, posed), NO_MAP, boot.id, posed[1]);
    assert.equal(plain.objects.length, 1, "the same box from (nearly) the same place: one object");
    assert.deepEqual(plain.objects[0].sightings.map(s => s.sequence), posed);
    const c = { x: 1, y: 2, yaw: Math.PI / 2 };
    const moved = (await objectsAt(store, outlinesWith(c, posed), NO_MAP, boot.id, posed[1])).objects[0], want = corrected(c, { x: plain.objects[0].cx, y: plain.objects[0].cy, yaw: 0 });
    assert.ok(Math.hypot(moved.cx - want.x, moved.cy - want.y) < 1e-6, `moved by the correction once: ${moved.cx}, ${moved.cy} against ${want.x}, ${want.y}`);
    const page = await pageObjects(store, outlinesWith(NO_CORRECTION, posed), NO_MAP, boot.id, posed[0]);
    assert.deepEqual(page.here.map(b => [b.label, b.bbox, b.floor]), [["chair", box.bbox, "floor"]]);
    // The width and size reach the page as place.ts gives them (a 200-wide box ~15 cm ahead: too small for a chair).
    const w = page.here[0].width!;
    assert.ok(w > 0.1 && w < 0.2 && page.here[0].size === "too_small", `${w}, ${page.here[0].size}`);
    assert.equal(page.map.length, 1);
    assert.deepEqual(page.map[0].sightings, [{ sequence: posed[0], n: 0 }], "only the boxes up to the snapshot");
    // The cell map at the snapshot reaches link.ts: all blocked, the rectangle covers occupied cells; no map, none.
    const fit = async (maps: typeof NO_MAP) => (await objectsAt(store, outlinesWith(NO_CORRECTION, posed), maps, boot.id, posed[1])).objects[0].fit;
    assert.ok((await fit(BLOCKED_MAP)).occupied > 0);
    assert.equal((await fit(NO_MAP)).occupied, 0);
  } finally { rmSync(directory, { recursive: true, force: true }); }
});

test("misses: a later snapshot with an ok run and no box counts, a failed run doesn't", { skip: noFirmware }, async () => {
  const directory = mkdtempSync(path.join(os.tmpdir(), "objects-db-"));
  const { store, boot } = await storeWithSnapshots(directory);
  try {
    const rows = await store.query(`SELECT sequence, x, y, yaw FROM snapshots WHERE boot_id = '${boot.id}' AND x IS NOT NULL ORDER BY sequence LIMIT 3`);
    assert.equal(rows.length, 3, "the test needs three snapshots with a pose");
    const [s0, s1, s2] = rows.map(r => ({ sequence: Number(r.sequence), x: Number(r.x), y: Number(r.y), yaw: Number(r.yaw) }));
    // Corrections that put snapshot 1 and 2 30 cm behind snapshot 0, facing the same way: a second stand looking at its box.
    const target = { x: s0.x - 0.3 * Math.cos(s0.yaw), y: s0.y - 0.3 * Math.sin(s0.yaw), yaw: s0.yaw };
    const onto = (raw: Planar): Planar => {
      const yaw = target.yaw - raw.yaw, c = Math.cos(yaw), s = Math.sin(yaw);
      return { x: target.x - (c * raw.x - s * raw.y), y: target.y - (s * raw.x + c * raw.y), yaw };
    };
    const corrections = new Map([[s0.sequence, NO_CORRECTION], [s1.sequence, onto(s1)], [s2.sequence, onto(s2)]]);
    const outlines: Pick<OutlineMaps, "at"> = {
      at: async () => ({ bands: [], correction: NO_CORRECTION, robot: null, path: [],
                         snapshots: [...corrections].map(([sequence, correction]) => ({ sequence, x: 0, y: 0, correction })) }),
    };
    const run = (sequence: number, result: "ok" | "failed") => ({ boot: boot.id, sequence, atMs: 0, model: "test", promptVersion: 7, thinking: false,
      reasoningBudget: null, seconds: 1, turns: 1, result, why: null, transcript: null });
    await saveRun(store, run(s0.sequence, "ok"), [{ label: "chair", bbox: [300, 300, 700, 700], confidence: 80 }]);
    await saveRun(store, run(s2.sequence, "failed"), []);
    const before = (await objectsAt(store, outlines, NO_MAP, boot.id, s2.sequence)).objects[0];
    assert.deepEqual([before.missed, before.lastSeen], [0, s0.sequence], "a failed run: no look");
    await saveRun(store, run(s1.sequence, "ok"), []);
    const after = (await objectsAt(store, outlines, NO_MAP, boot.id, s2.sequence)).objects[0];
    assert.deepEqual([after.missed, after.missedSince], [1, 1], "an ok run with no box: a miss");
  } finally { rmSync(directory, { recursive: true, force: true }); }
});
