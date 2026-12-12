// Tests for pose_check.ts on hand-made sights: one wall corrects the pose's turn and its
// distance across the wall, not along it; two walls at an angle correct the whole pose;
// a measurement too far off is left out; a wall made from an unsure pose doesn't make the
// pose surer; a wall's middle moved along it says the same. Run with `npm test`.
import { test } from "node:test";
import assert from "node:assert/strict";
import { PoseCheck } from "./pose_check.ts";
import { Walls, type Measurement, type Wall } from "./walls.ts";
import { BANDS, type Sight } from "./sights.ts";
import type { Edge } from "./shape.ts";
import { NO_DOUBT, type Pose } from "./pose.ts";
import { DEG, row, sight } from "./test_sights.ts";

const AT: Pose = { x: 0, y: 0, yaw: 0 }, ABOVE = BANDS[2];
const close = (a: number, b: number, eps: number) => assert.ok(Math.abs(a - b) < eps, `${a} vs ${b}`);
const along = (e: Edge): Sight[] => Array.from({ length: 21 }, (_, i) => {
  const x = e.ax + (e.bx - e.ax) * i / 20, y = e.ay + (e.by - e.ay) * i / 20;
  return sight(Math.atan2(y, x), Math.hypot(x, y));
});
const X_WALL: Edge = { ax: 1, ay: -0.5, bx: 1, by: 0.5, kind: "wall" }, Y_WALL: Edge = { ax: -0.5, ay: 1, bx: 0.5, by: 1, kind: "wall" };
// The robot truly at the origin; its frame placed at `placed` (odometry off by that much).
// A row facing along `facing` (in truth) reads a wall `at` metres ahead, square to it.
const frame = (placed: Pose, facing: number, at: number): Sight[] =>
  row(b => at / Math.cos(b - placed.yaw - facing), facing + placed.yaw, { x: placed.x, y: placed.y });
// Known walls, made from the true pose and seen there 10 times (sure); then, unless `still`,
// the pose's doubt grows by a full turn and a drive of 1 m out and back.
function known(edges: Edge[], still = false): { check: PoseCheck; walls: Walls } {
  const check = new PoseCheck(), walls = new Walls(ABOVE, check);
  walls.found(edges, 0, AT, check.doubt(), edges.flatMap(along));
  for (let i = 0; i < 10; i++) walls.apply(i, AT, check.doubt(), ...(() => { const ms = walls.measure(AT, check.doubt(), edges.flatMap(along)), c = check.check(ms); return [c.used, c.walls] as const; })());
  if (still) return { check, walls };
  check.moved(AT, { x: 0, y: 0, yaw: Math.PI });
  check.moved({ x: 0, y: 0, yaw: Math.PI }, { x: 0, y: 0, yaw: 2 * Math.PI });
  check.moved(AT, { x: 1, y: 0, yaw: 0 });
  check.moved({ x: 1, y: 0, yaw: 0 }, AT);
  return { check, walls };
}

test("odometry alone: the heading's doubt grows with the net turn (the turn scale) and a little with every turn; driving unsure turns it into position", () => {
  const turned = (steps: number[]) => {
    const check = new PoseCheck();
    let pose = AT;
    for (const deg of steps) { const next = { ...pose, yaw: pose.yaw + deg * DEG }; check.moved(pose, next); pose = next; }
    return check;
  };
  // A full turn in 30° steps: the turn scale's 2 % of it (7°), and the random part.
  const full = turned(Array(12).fill(30));
  close(full.doubt().yawRad, Math.sqrt((0.02 * 2 * Math.PI) ** 2 + 0.006 ** 2 * 2 * Math.PI), 1e-3);
  // A turn left and back: the scale's part cancels, only the random part is left (about 1°).
  const back = turned([...Array(6).fill(30), ...Array(6).fill(-30)]);
  close(back.doubt().yawRad, 0.006 * Math.sqrt(2 * Math.PI), 1e-3);
  // Driving 1 m with that unsure heading puts the position off sideways by about the heading's doubt.
  full.moved(AT, { x: 1, y: 0, yaw: 0 });
  assert.ok(full.doubt().xyM > 0.1, `${full.doubt().xyM}`);
  // What odometry added since a mark: all of it, then nothing after the mark.
  close(full.sinceMark().yawRad, Math.sqrt(full.doubt().yawRad ** 2), 0.02);
  full.mark();
  assert.equal(full.sinceMark().yawRad, 0);
  // Since a mark, a turn of 180° and back adds only what the net turn does (about the random part), not both halves.
  const there = turned([...Array(6).fill(30), ...Array(6).fill(-30)]);
  close(there.sinceMark().yawRad, there.doubt().yawRad, 1e-9);
});

test("one wall corrects the turn and the distance across it, not along it", () => {
  const { check, walls } = known([X_WALL]), placed = { x: 0.05, y: 0.05, yaw: 3 * DEG };
  const ms = walls.measure(placed, check.doubt(), frame(placed, 0, 1));
  const { pose: [dx, dy, dYaw], used } = check.check(ms);
  assert.equal(used.length, 1);
  close(dYaw, -3 * DEG, 0.5 * DEG);
  close(dx, -0.05, 0.015);
  close(dy, 0, 0.01); // along the wall: nothing to go by
});

test("two walls at an angle correct the whole pose", () => {
  const { check, walls } = known([X_WALL, Y_WALL]), placed = { x: 0.05, y: -0.04, yaw: 3 * DEG };
  const ms = walls.measure(placed, check.doubt(), [...frame(placed, 0, 1), ...frame(placed, Math.PI / 2, 1)]);
  assert.equal(ms.length, 2);
  const { pose: [dx, dy, dYaw] } = check.check(ms);
  close(dYaw, -3 * DEG, 0.5 * DEG);
  close(dx, -0.05, 0.015);
  close(dy, 0.04, 0.015);
  assert.ok(check.doubt().xyM < 0.02 && check.doubt().yawRad < 2 * DEG, JSON.stringify(check.doubt())); // from 2 cm and 10.9°
});

test("a measurement too far off for the doubts is left out: a thing moved", () => {
  const { check, walls } = known([X_WALL], true);
  // Wall and pose are sure. A measurement says the hits lie 20 cm behind the wall (made by
  // hand: measure() itself would not take hits that far off as on the wall).
  const [m] = walls.measure(AT, check.doubt(), frame(AT, 0, 1));
  const far = { ...m, z: [m.z[0] - 0.2, ...m.z.slice(1)] };
  const { pose, used } = check.check([far]);
  assert.deepEqual([used.length, ...pose], [0, 0, 0, 0]);
  // The same measurement as seen is used.
  assert.equal(check.check([m]).used.length, 1);
});

test("a wall made from an unsure pose, seen again from there, doesn't make the pose surer", () => {
  const check = new PoseCheck(), walls = new Walls(ABOVE, check), turned = { x: 0, y: 0, yaw: Math.PI };
  check.moved(AT, turned);
  check.moved(turned, { x: 0, y: 0, yaw: 2 * Math.PI });
  const before = check.doubt();
  walls.found([X_WALL], 0, AT, before, along(X_WALL));
  for (let i = 0; i < 10; i++) check.check(walls.measure(AT, check.doubt(), frame(AT, 0, 1)));
  close(check.doubt().yawRad, before.yawRad, 0.1 * DEG);
});

test("a wall's middle moved along it (recentred) changes nothing it says: the same hits give the same correction", () => {
  // Two checks, the same wall placed from the same unsure pose; in one its middle then moves 0.4 m along it.
  // The same hits (their middle 0.3 m along the wall from where its middle was) must move the pose the same.
  const wall = (): Wall => ({ number: 1, x: 1, y: 0, angle: Math.PI / 2, halfM: 0.5, endSd: [0.1, 0.1], cov: [0, 0, 0], surest: NO_DOUBT,
                              sightings: 0, firstFrame: 0, lastFrame: 0, through: 0 });
  const unsure = () => { const c = new PoseCheck(); c.moved(AT, { x: 0, y: 0, yaw: Math.PI }); c.moved({ x: 0, y: 0, yaw: Math.PI }, { x: 1, y: 0, yaw: 0 }); return c; };
  const [a, b] = [unsure(), unsure()], [wa, wb] = [wall(), wall()], s = 0.4, u0 = 0.3;
  a.added(wa, AT, [0.05 ** 2, 0, 0.1 ** 2]);
  b.added(wb, AT, [0.05 ** 2, 0, 0.1 ** 2]);
  b.recentred(wb, s);
  // The wall's own doubt where its middle now is: offset + s·turn.
  const [nn, nt, tt] = a.covOf(wa), [mn, mt, mm] = b.covOf(wb);
  close(mn, nn + 2 * s * nt + s * s * tt, 1e-12); close(mt, nt + s * tt, 1e-12); close(mm, tt, 1e-12);
  // hw: the hits' middle from the wall's; hp: from the robot's foot on the wall, the same in both.
  const m = (w: Wall, u: number): Measurement => ({ wall: w, z: [0.03, 2 * DEG], hw: [[1, u], [0, 1]], hp: [[-1, 0, u0], [0, 0, 1]],
                                                   r: [[1e-4, 0], [0, 1e-4]], hits: [], ends: [] });
  const ca = a.check([m(wa, u0)]), cb = b.check([m(wb, u0 - s)]);
  for (let i = 0; i < 3; i++) close(ca.pose[i], cb.pose[i], 1e-9);
  close(a.doubt().xyM, b.doubt().xyM, 1e-9);
  close(a.doubt().yawRad, b.doubt().yawRad, 1e-9);
});

test("a frame taken moving: hits on a wall lengthen it and are a sighting; hits too far off to be it are left out", () => {
  const { check, walls } = known([X_WALL], true), moving = { still: false, stand: 3 };
  const on = walls.checkPose(20, AT, frame(AT, 0, 1), moving);
  assert.equal(on.sightings.length, 1);
  assert.deepEqual(on.pose, AT);  // a moving frame never moves the pose
  // The pose and the wall sure, the hits 5 cm behind it, square on: each hit close enough to be on it,
  // all together too far off (the gate, PoseCheck.near): not that wall.
  const before = check.doubt(), behind = frame(AT, 0, 1.05);
  assert.equal(walls.measure(AT, before, behind).length, 1);
  assert.equal(check.near(walls.measure(AT, before, behind)).length, 0);
  assert.equal(walls.checkPose(21, AT, behind, moving).sightings.length, 0);
  assert.deepEqual(check.doubt(), before);
});
