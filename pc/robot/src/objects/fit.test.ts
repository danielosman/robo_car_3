// Tests for fit.ts: an object's rectangle fitted to the ToF's cells (step 2). Run with `npm test`.
import { test } from "node:test";
import assert from "node:assert/strict";
import { fitOf, type Shape, type Wedge } from "./fit.ts";
import type { Blocked } from "../maps/cell_map.ts";

const DEG = Math.PI / 180;
const key = (x: number, y: number) => `${Math.floor(x * 10)},${Math.floor(y * 10)}`;
// A cell map: the given cells occupied; free floor where `free` says (default: everywhere else).
function cellsOf(occupied: [number, number][], free: (x: number, y: number) => boolean = () => true): Blocked {
  const set = new Set(occupied.map(([x, y]) => key(x, y)));
  return { at: (x, y) => set.has(key(x, y)), free: (x, y) => !set.has(key(x, y)) && free(x, y), near: () => [] };
}
// The camera at the origin looking along +x at a thing at (x, 0), the box as wide as `w`.
const wedgeAt = (x: number, w: number): Wedge => ({ camX: 0, camY: 0, left: Math.atan2(w / 2, x), right: -Math.atan2(w / 2, x) });

test("a 60 × 40 table turned 45°, seen as its 4 legs: the fit turns it to 45°, onto them", () => {
  // The table's centre at (2, 0), its width axis at 45°: legs 5 cm in from its corners.
  const c = Math.cos(45 * DEG), s = Math.sin(45 * DEG), legs: [number, number][] = [];
  for (const i of [-1, 1]) for (const j of [-1, 1]) { const a = i * 0.25, b = j * 0.15; legs.push([2 + a * c - b * s, a * s + b * c]); }
  const shape: Shape = { cx: 2, cy: 0, view: 0, width: 0.6, depth: 0.4 };
  const f = fitOf(shape, [wedgeAt(2, 0.7)], cellsOf(legs), [], false);
  assert.equal(f.camera.occupied < 4, true, `square to the view it misses legs: ${f.camera.occupied}`);
  assert.equal(f.best.occupied, 4);
  const edge = ((f.best.angle / DEG) % 180 + 180) % 180;
  assert.ok(Math.abs(edge - 45) < 1, `its front edge at ${edge}°, the table's width at 45°`);
  assert.ok(f.options[0] === f.best && f.options[1] === f.camera, "the best, then the camera's");
});

test("2 occupied cells in front of a sofa don't pull it when that covers more free floor", () => {
  // The ToF sees the sofa's front face (the row 2.0-2.1 m occupied), not behind it (unknown);
  // 2 stray hits 15 cm before its front, free floor between.
  const shape: Shape = { cx: 2.5, cy: 0, view: 0, width: 1.5, depth: 1 };
  const front: [number, number][] = [];
  for (let y = -0.65; y <= 0.66; y += 0.1) front.push([2.05, y]);
  const f = fitOf(shape, [wedgeAt(2.5, 1.6)], cellsOf([...front, [1.86, 0.05], [1.86, -0.05]], x => x < 2.0), [], false);
  assert.equal(f.best, f.camera, `moved: ${JSON.stringify(f.best)}`);
  assert.equal(f.camera.occupied, 14);
});

test("a thing beside a wall isn't pulled onto it: the wall's cells aren't its own", () => {
  // A box 40 cm wide whose camera front is 15 cm before a wall at x = 2.4; the wall's cells occupied.
  const wall: [number, number][] = [];
  for (let y = -1; y <= 1; y += 0.1) wall.push([2.45, y]);
  const shape: Shape = { cx: 2.05, cy: 0, view: 0, width: 0.4, depth: 0.4 };
  const cells = cellsOf(wall, x => x < 2.4);
  const withWall = fitOf(shape, [wedgeAt(2, 0.5)], cells, [{ ax: 2.4, ay: -2, bx: 2.4, by: 2 }], false);
  assert.equal(withWall.options.every(o => o.occupied === 0), true, "the wall's cells are no one's");
  assert.equal(withWall.best, withWall.camera);
  const noWall = fitOf(shape, [wedgeAt(2, 0.5)], cells, [], false);
  assert.ok(noWall.best.along > 0, "without the wall known, its cells pull the box away");
});

test("a box near and cut at the top (maybe over the robot): its front edge read as its back when the cells say so", () => {
  // A 60 cm table seen from under it: its box's bottom edge (the point, 0.9 m) is its far legs.
  const shape: Shape = { cx: 1.2, cy: 0, view: 0, width: 0.6, depth: 0.6 };
  const legs: [number, number][] = [[0.36, 0.25], [0.36, -0.25], [0.86, 0.25], [0.86, -0.25]];
  const f = fitOf(shape, [{ camX: 0, camY: 0, left: 40 * DEG, right: -40 * DEG }], cellsOf(legs), [], true);
  assert.equal(f.best.back, true);
  assert.equal(f.best.occupied, 4);
  assert.ok(f.options.some(o => !o.back), "the other reading is kept for the model");
  assert.equal(fitOf(shape, [{ camX: 0, camY: 0, left: 40 * DEG, right: -40 * DEG }], cellsOf(legs), [], false).best.back, false);
});

test("nothing known: the camera's rectangle", () => {
  const shape: Shape = { cx: 2, cy: 0, view: 0, width: 0.5, depth: 0.5 };
  const f = fitOf(shape, [wedgeAt(2, 0.5)], { at: () => false, free: () => false, near: () => [] }, [], false);
  assert.equal(f.best, f.camera);
  assert.equal(f.options[0], f.camera);
});
