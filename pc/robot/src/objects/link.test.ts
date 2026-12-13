// Tests for link.ts: boxes made from known objects and poses, linked into objects. Run
// with `npm test`.
import { test } from "node:test";
import assert from "node:assert/strict";
import { objectsOf, sameKey, type SameAnswer, type Sighting } from "./link.ts";
import { place, type CameraGeometry, type SnapshotPoseLike } from "./place.ts";
import type { Label } from "./labels.ts";

const DEG = Math.PI / 180;
const CAM: CameraGeometry = { x: 0.025, y: -0.005, z: 0.108, width: 160, height: 120, focalPx: 188, tiltRad: -2 * DEG };

// A square object's footprint (centre, side, m).
interface Thing { x: number; y: number; side: number }
const outline = (t: Thing): [number, number][] => {
  const h = t.side / 2, pts: [number, number][] = [];
  for (let i = 0; i <= 20; i++) { const u = -h + i * t.side / 20; pts.push([t.x + u, t.y - h], [t.x + u, t.y + h], [t.x - h, t.y + u], [t.x + h, t.y + u]); }
  return pts;
};

// The box the camera at `pose` would see of the thing: its edges from the bearings of its
// outline, its bottom edge where the nearest point meets the floor (found by halving
// place.ts's own distance: place.ts is tested in place.test.ts, not here).
function boxOf(t: Thing, pose: SnapshotPoseLike): [number, number, number, number] {
  const c = Math.cos(pose.yaw), s = Math.sin(pose.yaw), camX = pose.x + c * CAM.x - s * CAM.y, camY = pose.y + s * CAM.x + c * CAM.y;
  const pts = outline(t), rel = pts.map(([x, y]) => Math.atan2(Math.sin(Math.atan2(y - camY, x - camX) - pose.yaw), Math.cos(Math.atan2(y - camY, x - camX) - pose.yaw)));
  const col = (a: number) => (CAM.width / 2 - CAM.focalPx * Math.tan(a)) / CAM.width * 1000;
  const x1 = col(Math.max(...rel)), x2 = col(Math.min(...rel)), near = Math.min(...pts.map(([x, y]) => Math.hypot(x - camX, y - camY)));
  let lo = 500, hi = 1000;
  for (let i = 0; i < 40; i++) {
    const y2 = (lo + hi) / 2, p = place({ label: "chair", bbox: [0, x1, y2, x2] }, pose, CAM);
    if (p.distanceM === null || p.distanceM > near) lo = y2; else hi = y2;
  }
  return [100, x1, (lo + hi) / 2, x2];
}

// A sighting of the thing from `truth`, given the pose `told` (the pose with its error).
let next = 0;
const sighting = (t: Thing, truth: SnapshotPoseLike, told: SnapshotPoseLike = truth, label: Label = "chair", sequence = ++next, n = 0): Sighting =>
  ({ label, confidence: 80, bbox: boxOf(t, truth), sequence, n, pose: told });

// A robot at (x, y) facing the point (tx, ty), turned by `turn`.
const facing = (x: number, y: number, tx: number, ty: number, turn = 0): SnapshotPoseLike => ({ x, y, yaw: Math.atan2(ty - y, tx - x) + turn, pitch: 0 });

test("a chair-like object seen from 3 stands with 2° and 10 cm of pose error comes out within 10 cm, one object, sure", () => {
  const chair: Thing = { x: 2, y: 1, side: 0.6 };
  // Each stand: its true place, the pose error it shares (a stand's snapshots share one), and two snapshots turned a little.
  const stands = [
    { x: 0.9, y: 1.1, err: { x: 0.07, y: -0.07, yaw: 2 * DEG } },
    { x: 1.3, y: 0.0, err: { x: -0.1, y: 0.0, yaw: -2 * DEG } },
    { x: 2.2, y: -0.2, err: { x: 0.0, y: 0.1, yaw: 1.5 * DEG } },
  ];
  const seen: Sighting[] = [];
  for (const s of stands) for (const turn of [-4 * DEG, 3 * DEG]) {
    const truth = facing(s.x, s.y, chair.x, chair.y, turn);
    seen.push(sighting(chair, truth, { ...truth, x: truth.x + s.err.x, y: truth.y + s.err.y, yaw: truth.yaw + s.err.yaw }));
  }
  const { objects } = objectsOf(seen, CAM);
  assert.equal(objects.length, 1, JSON.stringify(objects));
  const o = objects[0];
  assert.ok(Math.hypot(o.cx - chair.x, o.cy - chair.y) < 0.10, `centre off by ${Math.round(Math.hypot(o.cx - chair.x, o.cy - chair.y) * 100)} cm`);
  assert.equal(o.label, "chair");
  assert.equal(o.stands, 3);
  assert.equal(o.sure, true);
  assert.equal(o.sightings.length, 6);
  assert.ok(o.width >= 0.4 && o.width < 0.9, `${o.width}`);
});

test("two boxes of one snapshot never join, however close", () => {
  const a: Thing = { x: 2, y: 0, side: 0.4 }, b: Thing = { x: 2, y: 0.1, side: 0.4 }, pose = facing(0, 0, 2, 0);
  const { objects } = objectsOf([sighting(a, pose, pose, "box", 50, 0), sighting(b, pose, pose, "box", 50, 1)], CAM);
  assert.equal(objects.length, 2);
});

test("a box 1 m beside an object starts a new one; the same object seen again joins it", () => {
  const a: Thing = { x: 2, y: 0, side: 0.4 }, b: Thing = { x: 2, y: 1, side: 0.4 };
  const p1 = facing(0, 0, 2, 0), p2 = facing(0.05, 0.02, 2, 0.5);
  const { objects } = objectsOf([sighting(a, p1, p1, "box"), sighting(b, p2, p2, "box"), sighting(a, p2, p2, "box")], CAM);
  assert.equal(objects.length, 2);
  assert.deepEqual(objects.map(o => o.sightings.length), [2, 1]);
  assert.ok(Math.abs(objects[1].cy - 1) < 0.2, `${objects[1].cy}`);
});

test("a stand of 5 snapshots counts as much as a stand of 1", () => {
  const t: Thing = { x: 2, y: 0.5, side: 0.5 };
  // Stand A's pose is off by 10 cm, stand B's by -10 cm: where the point ends up shows their weights.
  const a = facing(0.5, 0, 2, 0.5), b = facing(1.5, -1, 2, 0.5);
  const told = (p: SnapshotPoseLike, dy: number) => ({ ...p, y: p.y + dy });
  const once = objectsOf([sighting(t, a, told(a, 0.1), "chair", 1), sighting(t, b, told(b, -0.1), "chair", 2)], CAM).objects;
  const five = objectsOf([1, 2, 3, 4, 5].map(k => sighting(t, a, told(a, 0.1), "chair", k)).concat(sighting(t, b, told(b, -0.1), "chair", 6)), CAM).objects;
  assert.equal(once.length, 1);
  assert.equal(five.length, 1);
  assert.equal(five[0].stands, 2);
  assert.ok(Math.hypot(five[0].cx - once[0].cx, five[0].cy - once[0].cy) < 0.005, `the same point: ${JSON.stringify([once[0], five[0]])}`);
});

test("stands: a snapshot turned 3° and moved 5 cm is the same stand, one 15 cm away is its own", () => {
  const t: Thing = { x: 2, y: 0.5, side: 0.5 }, a = facing(0.5, 0, 2, 0.5);
  const near = { ...a, x: a.x + 0.05, yaw: a.yaw + 3 * DEG }, away = { ...a, x: a.x - 0.15 };
  const { objects } = objectsOf([sighting(t, a), sighting(t, near), sighting(t, away)], CAM);
  assert.equal(objects.length, 1);
  assert.equal(objects[0].stands, 2);
  assert.equal(objects[0].sure, false, "two stands, nearly the same view: maybe");
});

test("the label: the largest sum of confidence / (1 + distance); a near chair beats a far box", () => {
  const t: Thing = { x: 2, y: 0, side: 0.5 };
  const near = facing(1.2, 0.3, 2, 0), far1 = facing(-0.5, 0, 2, 0), far2 = facing(-0.4, -0.8, 2, 0);
  const { objects } = objectsOf([sighting(t, far1, far1, "box"), sighting(t, near, near, "chair"), sighting(t, far2, far2, "box")], CAM);
  assert.equal(objects.length, 1);
  assert.equal(objects[0].label, "chair");  // two boxes against one chair: by count the box would win
});

test("a box cut off at the picture's bottom: its distance is only an upper bound", () => {
  const t: Thing = { x: 2, y: 0, side: 0.5 }, a = facing(0.6, 0.4, 2, 0), b = facing(0.8, -0.5, 2, 0);
  const whole = [sighting(t, a, a, "chair", 1), sighting(t, b, b, "chair", 2)];
  const cut = { ...sighting(t, facing(1.6, 0, 2, 0), facing(1.6, 0, 2, 0), "chair", 3) };
  cut.bbox = [cut.bbox[0], cut.bbox[1], 1000, cut.bbox[3]];  // the bottom cut: place.ts says much nearer than the truth
  const with3 = objectsOf([...whole, cut], CAM).objects, without = objectsOf(whole, CAM).objects;
  assert.equal(with3.length, 1, "it joins");
  assert.ok(Math.hypot(with3[0].cx - without[0].cx, with3[0].cy - without[0].cy) < 0.05, "and doesn't pull the point nearer");
});

test("left out: doors, doorways, persons, animals, boxes not on the floor; several in the gate counted, the nearest bearing wins", () => {
  const t: Thing = { x: 2, y: 0, side: 0.4 }, pose = facing(0, 0, 2, 0);
  const sky: Sighting = { label: "chair", confidence: 80, bbox: [100, 400, 300, 600], sequence: 9, n: 0, pose };  // bottom edge above the horizon
  const out = objectsOf([sighting(t, pose, pose, "door"), sighting(t, pose, pose, "person"), sighting(t, pose, pose, "animal"),
                         sighting(t, pose, pose, "doorway"), sky], CAM);
  assert.equal(out.objects.length, 0);
  // Two boxes side by side in one picture, then one picture with a box between them: both in its gate.
  const l: Thing = { x: 2, y: 0.15, side: 0.3 }, r: Thing = { x: 2, y: -0.15, side: 0.3 }, far = facing(-0.3, 0, 2, 0);
  const mid: Sighting = { ...sighting({ x: 2, y: 0.1, side: 0.3 }, far, far, "box", 21) };
  const both = objectsOf([sighting(l, pose, pose, "box", 20, 0), sighting(r, pose, pose, "box", 20, 1), mid], CAM);
  assert.equal(both.severalInGate, 1);
  assert.deepEqual(both.objects.map(o => o.sightings.length), [2, 1], "joins the one nearer its middle");
});

test("depth from width: a 20 cm box gets a rectangle as deep as it is wide; a 150 cm sofa 100 cm (the label's deepest)", () => {
  const pose = facing(0, 0, 2, 0);
  const [small] = objectsOf([sighting({ x: 1.5, y: 0, side: 0.2 }, pose, pose, "box")], CAM).objects;
  assert.ok(small.width > 0.18 && small.width < 0.26, `${small.width}`);
  assert.equal(small.depth, small.width);
  const [sofa] = objectsOf([sighting({ x: 2.2, y: 0, side: 1.5 }, pose, pose, "sofa")], CAM).objects;
  assert.ok(sofa.width >= 1.5, `${sofa.width}`);
  assert.equal(sofa.depth, 1.0);
  const [thin] = objectsOf([sighting({ x: 1.5, y: 0, side: 0.16 }, pose, pose, "object")], CAM).objects;
  assert.ok(thin.depth < 0.2 && thin.depth === thin.width, `a 16 cm object is 16 cm deep, not 53: ${thin.depth}`);
  const [table] = objectsOf([sighting({ x: 1.5, y: 0, side: 0.2 }, pose, pose, "table")], CAM).objects;
  assert.deepEqual([table.width, table.depth], [0.6, 0.6], "a narrow table box: the table's smallest, accepted for now");
});

test("the gate uses the same depth: a thin thing seen again 70 cm further is a new object, a 60 cm one joins", () => {
  const pose = facing(0, 0, 2, 0);
  const pair = (side: number, label: Label) =>
    objectsOf([sighting({ x: 0.6 + side / 2, y: 0, side }, pose, pose, label), sighting({ x: 1.3 + side / 2, y: 0, side }, pose, pose, label)], CAM).objects.length;
  assert.equal(pair(0.16, "object"), 2, "16 cm deep: the range must fit within ~67 cm (with the label's middle, 53 cm deep: ~85)");
  assert.equal(pair(0.6, "box"), 1, "60 cm deep: ~89 cm");
});

// A lookup of blocked cells (0.1 m, as the PC's cell map) from a list of [ix, iy]; the rest
// free floor when `floor`, else unknown.
const blockedAt = (cells: [number, number][], floor = false) => {
  const at = (x: number, y: number) => cells.some(([i, j]) => i === Math.floor(x / 0.1) && j === Math.floor(y / 0.1));
  return { at, free: (x: number, y: number) => floor && !at(x, y), near: () => cells.map(([i, j]): [number, number] => [(i + 0.5) * 0.1, (j + 0.5) * 0.1]) };
};
const frontOf = (o: { cx: number; cy: number; depth: number; angle: number }) => {
  const view = o.angle + Math.PI / 2;
  return { x: o.cx - Math.cos(view) * o.depth / 2, y: o.cy - Math.sin(view) * o.depth / 2, view };
};

test("step 2: the rectangle fitted to the ToF (fit.ts): a box onto its face 15 cm nearer; on free floor only, unconfirmed", () => {
  const pose = facing(0, 0, 2, 0), box: Thing = { x: 2, y: 0, side: 0.4 };
  const seen = [sighting(box, pose, pose, "box", 1)];
  const [plain] = objectsOf(seen, CAM).objects, f = frontOf(plain);
  assert.deepEqual([plain.fit.along, plain.fit.across, plain.fit.turn, plain.unconfirmed], [0, 0, 0, false], "no cells: the camera's");
  const face: [number, number][] = [-2, -1, 0, 1].map(j => [Math.floor((f.x - 0.1) / 0.1), j]);
  const [moved] = objectsOf(seen, CAM, { blocked: blockedAt(face, true) }).objects;
  assert.ok(moved.fit.along <= -0.1 && moved.fit.occupied === 4, JSON.stringify(moved.fit));
  assert.deepEqual([moved.cx, moved.cy, moved.angle], [moved.fit.cx, moved.fit.cy, moved.fit.angle]);
  assert.equal(moved.unconfirmed, false);
  assert.ok(moved.options.length >= 2 && moved.options[0] === moved.fit);
  assert.equal(objectsOf(seen, CAM, { blocked: blockedAt([], true) }).objects[0].unconfirmed, true, "a box on free floor only");
  const chair = objectsOf([sighting(box, pose, pose, "chair", 1)], CAM, { blocked: blockedAt([], true) }).objects[0];
  assert.equal(chair.unconfirmed, true, "a chair without one occupied cell");
});

// M8: where the camera looked (snapshots with an ok detect run) and found nothing of the object.
const look = (sequence: number, pose: SnapshotPoseLike) => ({ sequence, pose });

test("misses: a solid thing moved nearer onto its cells isn't hidden by them", () => {
  const pose = facing(0, 0, 2, 0), box: Thing = { x: 1.98, y: 0, side: 0.3 }, seen = [sighting(box, pose, pose, "box", 1)];
  const [plain] = objectsOf(seen, CAM).objects, f = frontOf(plain);
  const face: [number, number][] = [-2, -1, 0, 1].map(j => [Math.floor((f.x - 0.18) / 0.1), j]);  // its face, ~18 cm nearer: on the line before 0.2 m short
  const [o] = objectsOf(seen, CAM, { blocked: blockedAt(face), looks: [look(2, facing(0.5, 0.05, 2, 0))] }).objects;
  assert.ok(o.fit.along < -0.1, `${o.fit.along}`);
  assert.equal(o.missed, 1);
});

test("misses: an object missed from 3 stands has 3, all since its last sighting", () => {
  const chair: Thing = { x: 2, y: 0, side: 0.5 }, a = facing(0.5, 0, 2, 0);
  const looks = [look(1, a), look(2, facing(0.6, 0.8, 2, 0)), look(3, facing(0.6, -0.8, 2, 0)), look(4, facing(1, 0.3, 2, 0))];
  const [o] = objectsOf([sighting(chair, a, a, "chair", 1)], CAM, { looks }).objects;
  assert.deepEqual([o.stands, o.missed, o.missedSince, o.lastSeen], [1, 3, 3, 1]);
});

test("misses: not from far, not behind a blocked cell, not looking away, not before the first box; one stand 5 times counts once; seen again resets 'since'", () => {
  const chair: Thing = { x: 2, y: 0, side: 0.5 }, a = facing(0.5, 0, 2, 0), seen = [sighting(chair, a, a, "chair", 10)];
  const count = (looks: ReturnType<typeof look>[], blocked?: ReturnType<typeof blockedAt>) => objectsOf(seen, CAM, { looks, blocked }).objects[0].missed;
  assert.equal(count([look(11, facing(-1.5, 0, 2, 0))]), 0, "3.5 m away: too far");
  assert.equal(count([look(11, facing(1.9, 0, 2, 0))]), 0, "under 0.4 m: too near");
  assert.equal(count([look(11, facing(-0.55, 0, 2, 0))]), 1, "2.3 m: counts");
  assert.equal(count([look(11, facing(-0.85, 0, 2, 0))]), 0, "2.6 m: too far");
  const atPoint = blockedAt([[17, -1], [17, 0], [18, -1], [18, 0]]);  // round the chair's front point (~1.75, 0)
  assert.equal(count([look(11, facing(0.8, 0.5, 2, 0))], atPoint), 1, "cells at the point itself don't hide it (0.2 m short)");
  assert.equal(count([look(11, facing(0.8, 0.5, 2, 0, 40 * DEG))]), 0, "the point outside the view less 5°");
  assert.equal(count([look(9, facing(0.8, 0.5, 2, 0))]), 0, "before its first box");
  assert.equal(count([look(11, facing(0.8, 0.5, 2, 0))]), 1);
  const wall = blockedAt([[13, 1], [13, 2], [13, 3], [14, 2]]);  // cells around (1.35, 0.25), between (0.8, 0.5) and the chair
  assert.equal(count([look(11, facing(0.8, 0.5, 2, 0))], wall), 0, "behind a blocked cell");
  const stand = [11, 12, 13, 14, 15].map(k => look(k, facing(0.8 + k * 0.005, 0.5, 2, 0, k * 0.5 * DEG)));
  assert.equal(count(stand), 1, "one stand's 5 misses count once");
  // Missed from two stands, then seen again: 2 missed, none since.
  const b = facing(0.8, -0.6, 2, 0), again = objectsOf([...seen, sighting(chair, b, b, "chair", 20)], CAM,
    { looks: [look(11, facing(0.8, 0.5, 2, 0)), look(12, facing(1.0, 0.9, 2, 0)), look(20, b)] }).objects[0];
  assert.deepEqual([again.missed, again.missedSince, again.lastSeen], [2, 0, 20]);
});

test("misses: a box of that snapshot inside the object's gate is no miss, though it joined another object", () => {
  const l: Thing = { x: 2, y: 0.15, side: 0.3 }, r: Thing = { x: 2, y: -0.15, side: 0.3 }, a = facing(0, 0, 2, 0), far = facing(-0.3, 0, 2, 0);
  // At 21 one box between the two: it joins one of them, and lies in both gates.
  const mid = sighting({ x: 2, y: 0.1, side: 0.3 }, far, far, "box", 21);
  const out = objectsOf([sighting(l, a, a, "box", 20, 0), sighting(r, a, a, "box", 20, 1), mid], CAM, { looks: [look(20, a), look(21, far)] });
  assert.equal(out.severalInGate, 1);
  assert.deepEqual(out.objects.map(o => o.missed), [0, 0]);
});

// Step 1: boxes cleaned before linking (doc/OBJECT_PLACING_PLAN.md).
test("narrow boxes (under 15 cm) never start an object: alone left out, beside a chair's boxes they join it", () => {
  const leg: Thing = { x: 1.5, y: 0, side: 0.05 }, pose = facing(0, 0, 1.5, 0), other = facing(0.1, 0.6, 1.5, 0);
  const alone = objectsOf([sighting(leg, pose, pose, "object", 1)], CAM);
  assert.deepEqual([alone.objects.length, alone.leftOut.narrow], [0, 1]);
  // The narrow box comes first; the chair's boxes later: it still joins (narrow boxes go second).
  const chair: Thing = { x: 1.6, y: 0, side: 0.45 };
  const joined = objectsOf([sighting(leg, pose, pose, "object", 1), sighting(chair, pose, pose, "chair", 2), sighting(chair, other, other, "chair", 3)], CAM);
  assert.equal(joined.objects.length, 1);
  assert.equal(joined.objects[0].sightings.length, 3);
  assert.equal(joined.objects[0].label, "chair");
  assert.equal(joined.leftOut.narrow, 0);
});

test("far boxes (over 2.5 m) never link", () => {
  const pose = facing(0, 0, 3, 0), sofa: Thing = { x: 3.3, y: 0, side: 1 };
  const out = objectsOf([sighting(sofa, pose, pose, "sofa", 1)], CAM);
  assert.deepEqual([out.objects.length, out.leftOut.far], [0, 1]);
});

test("narrow boxes join without changing the object: a table and 3 leg boxes (2 from its own pictures) keep its point, size and label", () => {
  const a = facing(0, 0, 1.6, 0), b = facing(0.1, 0.6, 1.6, 0), table: Thing = { x: 1.6, y: 0, side: 1.2 };
  const tableOnly = [sighting(table, a, a, "table", 1, 0), sighting(table, b, b, "table", 2, 0)];
  const legs = [sighting({ x: 1.1, y: 0.5, side: 0.05 }, a, a, "object", 1, 1), sighting({ x: 1.1, y: -0.5, side: 0.05 }, b, b, "object", 2, 1),
                sighting({ x: 1.1, y: 0.5, side: 0.05 }, b, b, "object", 3, 0)];
  const alone = objectsOf(tableOnly, CAM), withLegs = objectsOf([...tableOnly, ...legs], CAM);
  assert.equal(withLegs.objects.length, 1);
  assert.equal(withLegs.leftOut.narrow, 0, "legs in the table's own pictures are part of it, not left out");
  const [t0, t1] = [alone.objects[0], withLegs.objects[0]];
  assert.equal(t1.sightings.length, 5);
  assert.deepEqual([t1.label, t1.width, t1.depth], [t0.label, t0.width, t0.depth]);
  for (const k of ["cx", "cy", "angle"] as const) assert.ok(Math.abs(t1[k] - t0[k]) < 1e-9, `${k}: ${t1[k]} vs ${t0[k]}`);
});

test("a leg box from another side: joins when inside the table, leaves its place, turn and sure alone; one beside it doesn't join", () => {
  const a = facing(0, 0, 1.6, 0), b = facing(0.1, 0.1, 1.6, 0), table: Thing = { x: 1.6, y: 0, side: 1.2 };
  const tableOnly = [sighting(table, a, a, "table", 1, 0), sighting(table, b, b, "table", 2, 0)];
  const [t0] = objectsOf(tableOnly, CAM).objects;
  // Seen from the side (90° round) and from behind: legs inside the table's rectangle.
  const side = facing(1.6, -1.4, 1.6, 0), behind = facing(3, 0, 1.6, 0);
  for (const [cam, leg] of [[side, { x: 1.6, y: -0.3 }], [behind, { x: 1.9, y: 0.4 }], [behind, { x: 1.4, y: 0 }]] as const) {
    const out = objectsOf([...tableOnly, sighting({ ...leg, side: 0.05 }, cam, cam, "object", 3, 0)], CAM);
    assert.deepEqual([out.objects.length, out.leftOut.narrow, out.objects[0].sightings.length], [1, 0, 3], JSON.stringify(leg));
    const t1 = out.objects[0];
    assert.equal(t1.sure, t0.sure);
    for (const k of ["cx", "cy", "angle", "width"] as const) assert.ok(Math.abs(t1[k] - t0[k]) < 1e-9, `${k}: ${t1[k]} vs ${t0[k]}`);
  }
  // A leg 60 cm beside the table, seen from the side: not the table's.
  const beside = objectsOf([...tableOnly, sighting({ x: 1.6, y: -1.0, side: 0.05 }, behind, behind, "object", 3, 0)], CAM);
  assert.equal(beside.leftOut.narrow, 1);
});

test("step 4a: two objects 20 cm apart are one open question; answered same, one object with the label the model saw; answered not, two", () => {
  const pose = facing(0, 0, 2, 0.3), a: Thing = { x: 2, y: 0, side: 0.4 }, b: Thing = { x: 2, y: 0.6, side: 0.4 };
  const seen = [sighting(a, pose, pose, "box", 1, 0), sighting(b, pose, pose, "cabinet", 1, 1)];
  const open = objectsOf(seen, CAM);
  assert.equal(open.objects.length, 2);
  assert.equal(open.questions.length, 1);
  const [q] = open.questions;
  assert.equal(q.key, sameKey(["1:0"], ["1:1"]));
  assert.deepEqual(q.sides.map(s => [s.label, s.views.map(v => `${v.sequence}:${v.n}`)]), [["box", ["1:0"]], ["cabinet", ["1:1"]]]);
  assert.ok(Math.abs(q.apart - 0.6) < 0.1, `${q.apart}`);
  assert.ok(open.objects.every(o => o.unasked));
  const same = objectsOf(seen, CAM, { same: new Map([[q.key, { same: true, labels: ["cabinet", "cabinet"] as const }]]) });
  assert.deepEqual([same.objects.length, same.objects[0].label, same.objects[0].sightings.length, same.questions.length, same.objects[0].unasked],
                   [1, "cabinet", 2, 0, false]);
  const apart = objectsOf(seen, CAM, { same: new Map([[q.key, { same: false, labels: ["box", "sofa"] as const }]]) });
  assert.deepEqual(apart.objects.map(o => o.label), ["box", "sofa"], "not the same: each side's label as the model saw it");
  assert.equal(apart.questions.length, 0);
  // A new sighting of one side: the answer still holds (its sides are still within the objects).
  const later = [...seen, sighting(a, facing(0.05, 0, 2, 0.3), facing(0.05, 0, 2, 0.3), "box", 2, 0)];
  assert.equal(objectsOf(later, CAM, { same: new Map([[q.key, { same: false, labels: [null, null] as const }]]) }).questions.length, 0);
  assert.equal(objectsOf(later, CAM, { same: new Map([[q.key, { same: true, labels: [null, null] as const }]]) }).objects.length, 1);
});

test("step 4a: answers chain: A same as B and A same as C make one object, with no new question", () => {
  const pose = facing(0, 0, 2, 0.3), things: Thing[] = [{ x: 2, y: -0.5, side: 0.4 }, { x: 2, y: 0, side: 0.4 }, { x: 2, y: 0.5, side: 0.4 }];
  const seen = things.map((t, n) => sighting(t, pose, pose, "box", 1, n));
  const yes: SameAnswer = { same: true, labels: [null, null] };
  const out = objectsOf(seen, CAM, { same: new Map([[sameKey(["1:1"], ["1:0"]), yes], [sameKey(["1:1"], ["1:2"]), yes]]) });
  assert.deepEqual([out.objects.length, out.objects[0].sightings.length, out.questions.length], [1, 3, 0]);
});
