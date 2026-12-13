// Tests for cell_map.ts, the PC's cell map (the robot's map code in the helper): a
// zone's reading placed in the world with the boot's mounting (hand-computed cases); a
// boot's map at a snapshot built from the frames stored before it: a wall ahead, a drive
// stopped by the robot's own rule, the whole-house tiles once the robot has gone far,
// back in time and forward again, the same after the server starts again; a failing placement says so. Run with `npm test`.
import { test } from "node:test";
import assert from "node:assert/strict";
import { mkdtempSync, rmSync } from "node:fs";
import os from "node:os";
import path from "node:path";
import { CellMaps, blockedIn, seenIn, type CellMapView } from "./cell_map.ts";
import { Store } from "../store.ts";
import { loadMounting, type Mounting } from "../mounting.ts";
import { WIRE_VERSION } from "../wire.ts";
import { tileColumns, COLUMN } from "../snapshot.ts";
import { cellMapAt } from "../snapshots_api.ts";
import { mapPng } from "../api/map.ts";
import { noFirmware, snapshotAgain, storeWithSnapshots } from "../test_store.ts";
import type { PosedFrame, Zone } from "../tof_format.ts";

const DEG = Math.PI / 180;
const close = (a: number, b: number, eps = 2e-3) => assert.ok(Math.abs(a - b) < eps, `${a} vs ${b}`);
const now = loadMounting();
// A mounting from before the PCB was lifted: the ToF at 7 cm.
const before: Mounting = { ...now, tof: { ...now.tof, z_m: 0.07 } };

// A frame at pose (x, y, yaw, pitch): rows 1-4 read mm (sure; 0: unsure, they tell
// nothing), rows 5-8 unsure.
const frame = (number: number, mm: number, x = 0, y = 0, yaw = 0, pitch = 0): PosedFrame => ({
  number, robotClockUs: number * 100000, periodUs: 100000, x, y, yaw, pitch, turn: 0, still: true, poseKnown: true, beyondMm: 2550,
  zones: Array.from({ length: 64 }, (_, k): Zone => ({ distanceMm: mm, signal: 50, sigmaMm: 5, kind: k < 32 && mm ? "sure" : "unsure", targets: 1 })),
});

async function withStore(fn: (store: Store, maps: CellMaps) => Promise<void>): Promise<void> {
  const directory = mkdtempSync(path.join(os.tmpdir(), "robocar-cellmap-"));
  const store = new Store(path.join(directory, "test.duckdb"));
  const maps = new CellMaps(store);
  try { await fn(store, maps); } finally { maps.close(); rmSync(directory, { recursive: true, force: true }); }
}

test("rays: each zone's reading in the world, with the boot's own mounting", () => withStore(async (store, maps) => {
  await store.openBoot({ version: WIRE_VERSION, bootId: "0000beef", build: "test" }, before);
  const Z = 0.07, h = 2.8125 * DEG, zone = (row: number, col: number) => (row - 1) * 8 + col - 1;
  // Row 4, column 4 (1-8): half a zone up and half a zone left of straight ahead.
  let r = (await maps.rays("0000beef", frame(1, 1000)))[zone(4, 4)]!;
  assert.equal(r.verdict, "obstacle");
  close(r.point[0], before.tof.x_m + Math.cos(h) * Math.cos(h));
  close(r.point[1], before.tof.y_m + Math.cos(h) * Math.sin(h));
  close(r.point[2], Z + Math.sin(h));
  // The robot at (1, 2), turned 90° left: forward is +y, left is -x.
  r = (await maps.rays("0000beef", frame(1, 1000, 1, 2, 90 * DEG)))[zone(4, 4)]!;
  close(r.point[0], 1 - before.tof.y_m - Math.cos(h) * Math.sin(h));
  close(r.point[1], 2 + before.tof.x_m + Math.cos(h) * Math.cos(h));
  // Nose up by half a zone: row 4's ray rises by a whole zone.
  r = (await maps.rays("0000beef", frame(1, 1000, 0, 0, 0, h)))[zone(4, 4)]!;
  close(r.point[2], Z + Math.sin(2 * h));
  // Unsure zones and frames without a pose: nothing.
  assert.equal((await maps.rays("0000beef", frame(1, 1000)))[zone(5, 4)], null);
  assert.ok((await maps.rays("0000beef", { ...frame(1, 1000), poseKnown: false })).every(z => z === null));
}));

// A world column of a map: the window's inside it, its tiles' outside.
function column(v: CellMapView, cx: number, cy: number): number {
  if (cx >= v.originX && cx < v.originX + v.cellsX && cy >= v.originY && cy < v.originY + v.cellsY)
    return v.columns[(cx - v.originX) * v.cellsY + (cy - v.originY)];
  const t = v.tiles.find(t => t.tx === Math.floor((cx + 10) / 20) && t.ty === Math.floor((cy + 10) / 20));
  return t ? tileColumns(t)[(cx - (t.tx * 20 - 10)) * 20 + (cy - (t.ty * 20 - 10))] : COLUMN.UNKNOWN;
}

test("a boot's map at a snapshot: a wall ahead, a drive stopped; tiles; back in time; after a restart", { skip: noFirmware }, async () => {
  const directory = mkdtempSync(path.join(os.tmpdir(), "robocar-cellmap-"));
  const { store, boot } = await storeWithSnapshots(directory);
  const maps = new CellMaps(store);
  try {
    // Snapshots 1-3 come first; then frames at the origin facing a wall 50 cm ahead, then
    // snapshot 3 again; then frames 3.6 m away (the window follows), then snapshot 2 again.
    for (let n = 1; n <= 5; n++) void store.tof(boot, boot.tof({ format: "compact", move: 1, tUs: n * 100000, frame: frame(n, 500) }));
    await snapshotAgain(store, boot, directory, 3);
    for (let n = 6; n <= 8; n++) void store.tof(boot, boot.tof({ format: "compact", move: 2, tUs: n * 100000, frame: frame(n, 0, 3.6) }));
    await snapshotAgain(store, boot, directory, 2);
    const drive = (sequence: number, metres: number) => maps.atSnapshot(boot.id, sequence, m => m.drive(0, 0, 0, metres));

    // At 3: blocked columns from x 50 cm; a 1 m drive stops 15 cm before them, measured from
    // its front edge (9.5 cm from the centre); one backwards doesn't.
    const ahead = (await drive(3, 1))!;
    assert.ok(ahead.obstacle && ahead.movedM > 0.15 && ahead.movedM < 0.3, JSON.stringify(ahead));
    assert.deepEqual(await drive(3, -1), { movedM: 1, obstacle: false, unseenFloor: false });
    assert.deepEqual(await drive(3, 0.1), { movedM: 0.1, obstacle: false, unseenFloor: false });
    assert.equal(await maps.atSnapshot(boot.id, 3, m => m.obstacleWithin(0, 0, 0.3)), false);
    assert.equal(await maps.atSnapshot(boot.id, 3, m => m.obstacleWithin(0.4, 0, 0.3)), true);
    const at3 = (await maps.viewAtSnapshot(boot.id, 3))!;
    assert.deepEqual([at3.view.originX, at3.view.originY, at3.view.cellsX, at3.view.cellsY, at3.view.cells.length, at3.view.tiles.length],
                     [-30, -30, 60, 60, 3 * 3600, 0]);
    assert.equal(column(at3.view, 5, 0), COLUMN.BLOCKED);   // x 50-60 cm
    assert.equal(column(at3.view, 0, 0), COLUMN.DRIVABLE);  // under the robot
    // At 2: the window moved by two tiles; the wall is in the whole-house tiles now, and
    // the PNG covers both the tile (tx 0: cells -10..9) and the window (cells 10..69).
    const at2 = (await maps.viewAtSnapshot(boot.id, 2))!.view;
    assert.equal(at2.originX, 10);
    assert.ok(at2.tiles.length > 0);
    assert.equal(column(at2, 5, 0), COLUMN.BLOCKED);
    const png2 = mapPng((await cellMapAt(store, maps, boot.id, 2))!);
    assert.deepEqual([png2.readUInt32BE(16), png2.readUInt32BE(20)], [60 * 6, 80 * 6]);
    // Back in time: before any frame nothing ahead; then forward again, the same.
    assert.deepEqual(await drive(1, 1), { movedM: 1, obstacle: false, unseenFloor: false });
    assert.deepEqual(await drive(3, 1), ahead);
    assert.equal(await maps.atSnapshot(boot.id, 99, async () => 1), null);
    // A new server: the same map from the store.
    const again = new CellMaps(store);
    try { assert.deepEqual(await again.atSnapshot(boot.id, 3, m => m.drive(0, 0, 0, 1)), ahead); } finally { again.close(); }
  } finally { maps.close(); rmSync(directory, { recursive: true, force: true }); }
});

test("an unknown boot: an error", () => withStore(async (_store, maps) => {
  await assert.rejects(maps.rays("00000000", frame(1, 500)), /no boot 00000000/);
}));

test("placed by an outline map that fails: the read fails and says why", async () => {
  const directory = mkdtempSync(path.join(os.tmpdir(), "robocar-cellmap-"));
  const { store } = await storeWithSnapshots(directory), boot = (await store.query("SELECT boot_id FROM snapshots LIMIT 1"))[0].boot_id as string;
  const maps = new CellMaps(store);
  maps.placeBy({ placement: () => Promise.reject(new Error("a bug")) });
  try {
    await assert.rejects(maps.viewAtSnapshot(boot, 1), /placed by the outline map, which failed: a bug/);
  } finally { maps.close(); rmSync(directory, { recursive: true, force: true }); }
});

test("blockedIn: the window where it reaches, else the tiles; blocked and overhang only", () => {
  const columns = new Array(3600).fill(COLUMN.DRIVABLE);
  columns[(12 - 10) * 60 + (5 - 0)] = COLUMN.BLOCKED;    // world cell (12, 5): window origin (10, 0)
  columns[(13 - 10) * 60 + (5 - 0)] = COLUMN.OVERHANG;
  columns[(14 - 10) * 60 + (5 - 0)] = COLUMN.NO_FLOOR;
  const tile = Buffer.alloc(200);                          // tile (0, -1): cells -10..9, -30..-11
  const k = (3 + 10) * 20 + (-25 + 30);                   // world cell (3, -25)
  tile[k >> 1] = k & 1 ? COLUMN.BLOCKED << 4 : COLUMN.BLOCKED;
  const view: CellMapView = { originX: 10, originY: 0, cellsX: 60, cellsY: 60, cells: Buffer.alloc(0), columns, confidence: [], tiles: [{ tx: 0, ty: -1, columns: tile }], seen: Buffer.alloc(4) };
  const b = blockedIn(view), at = b.at;
  assert.deepEqual([at(1.25, 0.55), at(1.35, 0.55), at(1.45, 0.55), at(1.15, 0.55)], [true, true, false, false]);
  assert.deepEqual([at(0.35, -2.45), at(0.45, -2.45)], [true, false], "outside the window: the tiles");
  const centres = b.near(1.3, 0.5, 0.1).map(([x, y]) => [Math.round(x * 100), Math.round(y * 100)]);
  assert.deepEqual(centres, [[125, 55], [135, 55]], "near: the cells' centres");
  assert.equal(blockedIn(null).at(1.25, 0.55), false, "no map: nothing blocked");
});

test("seen: each column's last frames judged free and occupied, as the map was at the snapshot", { skip: noFirmware }, async () => {
  const directory = mkdtempSync(path.join(os.tmpdir(), "robocar-cellmap-"));
  const { store, boot } = await storeWithSnapshots(directory);
  const maps = new CellMaps(store);
  try {
    // Frames 1-5: a wall 50 cm ahead; snapshot 3 again; frames 6-10: the wall gone, a
    // reading at 1.5 m through where it stood; snapshot 2 again.
    for (let n = 1; n <= 5; n++) void store.tof(boot, boot.tof({ format: "compact", move: 1, tUs: n * 100000, frame: frame(n, 500) }));
    await snapshotAgain(store, boot, directory, 3);
    for (let n = 6; n <= 10; n++) void store.tof(boot, boot.tof({ format: "compact", move: 2, tUs: n * 100000, frame: frame(n, 1500) }));
    await snapshotAgain(store, boot, directory, 2);
    // Frames 11-13: a reading at 2.5 m, too weak to count (q < 0.3); snapshot 1 again.
    for (let n = 11; n <= 13; n++) void store.tof(boot, boot.tof({ format: "compact", move: 3, tUs: n * 100000, frame: frame(n, 2500) }));
    await snapshotAgain(store, boot, directory, 1);
    const at1 = seenIn((await maps.viewAtSnapshot(boot.id, 1))!.view);
    assert.equal(at1(2.55, 0.05).lastOccupied, null, "a far, weak reading");
    assert.equal(at1(1.55, 0.05).lastOccupied, 10, "the 1.5 m wall");
    const at3 = seenIn((await maps.viewAtSnapshot(boot.id, 3))!.view), at2 = seenIn((await maps.viewAtSnapshot(boot.id, 2))!.view);
    assert.deepEqual(at3(0.55, 0.05), { lastFree: null, lastOccupied: 5, cleared: false }, "the wall");
    assert.equal(at3(0.35, 0.05).lastFree, 5, "the floor before it, seen through");
    assert.deepEqual(at2(0.55, 0.05), { lastFree: 10, lastOccupied: 5, cleared: true }, "seen free after the wall went");
    assert.deepEqual(at2(4, 4), { lastFree: null, lastOccupied: null, cleared: false }, "never seen");
  } finally { maps.close(); rmSync(directory, { recursive: true, force: true }); }
});

test("seenIn: cleared only when each layer seen occupied was seen free after, in that layer", () => {
  // The helper's 'S' answer: per column cx, cy, then L1 free, L1 occupied, L2 free, L2 occupied.
  const rows = [[1, 0, 9, 5, 0, 0], [2, 0, 9, 0, 0, 5], [3, 0, 9, 5, 9, 7], [4, 0, 9, 5, 3, 7], [-200, 0, 0, 0, 0, 0]];
  const b = Buffer.alloc(4 + 20 * rows.length);
  b.writeUInt32LE(rows.length, 0);
  rows.forEach(([cx, cy, ...v], i) => { b.writeInt16LE(cx, 4 + 20 * i); b.writeInt16LE(cy, 6 + 20 * i); v.forEach((n, k) => b.writeUInt32LE(n, 8 + 20 * i + 4 * k)); });
  const seen = seenIn({ originX: 0, originY: 0, cellsX: 0, cellsY: 0, cells: Buffer.alloc(0), columns: [], confidence: [], tiles: [], seen: b });
  assert.deepEqual(seen(0.15, 0.05), { lastFree: 9, lastOccupied: 5, cleared: true }, "L1 occupied, then free");
  assert.deepEqual(seen(0.25, 0.05), { lastFree: 9, lastOccupied: 5, cleared: false }, "an overhang: L2 occupied, L1 free never clears it");
  assert.equal(seen(0.35, 0.05).cleared, true, "both layers seen free after");
  assert.equal(seen(0.45, 0.05).cleared, false, "L2 seen free before it was occupied");
  assert.deepEqual(seen(-0.05, 0.05), { lastFree: null, lastOccupied: null, cleared: false });
});
