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

// An outline map that gives every snapshot the same correction.
const outlinesWith = (c: Planar, sequences: number[]): Pick<OutlineMaps, "at"> => ({
  at: async () => ({ bands: [], correction: c, robot: null, path: [], snapshots: sequences.map(sequence => ({ sequence, x: 0, y: 0, correction: c })) }),
});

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
    const plain = await objectsAt(store, outlinesWith(NO_CORRECTION, posed), boot.id, posed[1]);
    assert.equal(plain.objects.length, 1, "the same box from (nearly) the same place: one object");
    assert.deepEqual(plain.objects[0].sightings.map(s => s.sequence), posed);
    const c = { x: 1, y: 2, yaw: Math.PI / 2 };
    const moved = (await objectsAt(store, outlinesWith(c, posed), boot.id, posed[1])).objects[0], want = corrected(c, { x: plain.objects[0].cx, y: plain.objects[0].cy, yaw: 0 });
    assert.ok(Math.hypot(moved.cx - want.x, moved.cy - want.y) < 1e-6, `moved by the correction once: ${moved.cx}, ${moved.cy} against ${want.x}, ${want.y}`);
    const page = await pageObjects(store, outlinesWith(NO_CORRECTION, posed), boot.id, posed[0]);
    assert.deepEqual(page.here.map(b => [b.label, b.bbox, b.floor]), [["chair", box.bbox, "floor"]]);
    assert.equal(page.map.length, 1);
    assert.deepEqual(page.map[0].sightings, [{ sequence: posed[0], n: 0 }], "only the boxes up to the snapshot");
  } finally { rmSync(directory, { recursive: true, force: true }); }
});
