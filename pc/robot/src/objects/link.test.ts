// Tests for link.ts: boxes made from known objects and poses, linked into objects. Run
// with `npm test`.
import { test } from "node:test";
import assert from "node:assert/strict";
import { objectsOf, type Sighting } from "./link.ts";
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
