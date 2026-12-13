// An object's rectangle fitted to the ToF's cells (doc/OBJECT_PLACING_PLAN.md, step 2).
// Code offers options (the camera's rectangle turned, shifted, and for an object that may
// stand over the robot read with its front edge as its back) and scores each by the cell
// map: the occupied cells it covers, less a tenth of the free ones (a chair's 4 legs among 20
// free cells still beat half of it), less a cost for moving it. Occupied cells count only
// when the object's own: inside one of its boxes' wedges (the box's edges widened by 3°);
// cells within 10 cm of a wall of the outline map don't count at all (a thing beside a wall
// isn't pulled onto it). The camera's rectangle stays unless an option covers more occupied
// cells (at least 2) and scores better (a move never makes the fit to the ToF worse, nor goes
// off free floor into the unknown). A turn other than the camera's (0°) or along a near long
// wall costs one cell: most furniture stands square to the walls, and the camera measured
// the width across the view.
//   fitOf(shape, wedges, cells, walls, mayBeUnder)  the best option, the camera's, a few
//                                                  distinct ones for the model (step 3b)
import type { Blocked } from "../maps/cell_map.ts";

// A rectangle as the camera gives it: its centre, the mean view (the direction its depth runs),
// its width (across the view) and depth.
export interface Shape { cx: number; cy: number; view: number; width: number; depth: number }
// A box's wedge: the camera and the box's edge bearings (map frame, left > right).
export interface Wedge { camX: number; camY: number; left: number; right: number }
// A wall's edge; long: its wall is long enough to set the furniture's direction.
export interface Segment { ax: number; ay: number; bx: number; by: number; long?: boolean }
// An option: turned by `turn` (rad) from square to the view, moved `along` the view (m, +
// away from the cameras) and `across` it (+ to the left); back: the camera's front edge read
// as the object's back. Its rectangle (centre, angle of the width axis) and the cells it covers.
export interface Option {
  turn: number; along: number; across: number; back: boolean;
  cx: number; cy: number; angle: number; occupied: number; free: number; score: number;
}
export interface Fit { best: Option; camera: Option; options: Option[] }

const DEG = Math.PI / 180, CELL_M = 0.1;
const TURNS = [0, 30, 45, 60, 90, 120, 135, 150].map(d => d * DEG);
const ALONG_M = 0.2, ACROSS_M = 0.1, STEP_M = 0.05;
const FREE_WEIGHT = 0.1;       // a free cell against an occupied one
const MOVE_COST = 2;           // score lost per metre moved
const TURN_COST = 1;           // a turn that is neither the camera's nor along a near wall (most furniture stands square to the walls)
const GAIN = 2;                // an option must cover this many more occupied cells than the camera's to replace it
const WIDEN = 3 * DEG;         // a wedge's edges widened (the heading's doubt)
const WALL_M = 0.1;            // cells this close to a wall aren't the object's
const WALL_NEAR_M = 1.5;       // long walls this close offer their direction as a turn
const SAME_TURN = 3 * DEG;
const KEPT = 4;                // distinct options kept for the model...
const KEPT_WITHIN = 2;         // ...scoring at most this much below the best

const angleDiff = (a: number, b: number) => Math.atan2(Math.sin(a - b), Math.cos(a - b));
function toSegment(px: number, py: number, s: Segment): number {
  const dx = s.bx - s.ax, dy = s.by - s.ay, l2 = dx * dx + dy * dy;
  const t = l2 ? Math.max(0, Math.min(1, ((px - s.ax) * dx + (py - s.ay) * dy) / l2)) : 0;
  return Math.hypot(px - s.ax - t * dx, py - s.ay - t * dy);
}

export function fitOf(shape: Shape, wedges: readonly Wedge[], cells: Blocked, walls: readonly Segment[], mayBeUnder: boolean): Fit {
  const { cx, cy, view, width, depth } = shape, ux = Math.cos(view), uy = Math.sin(view);
  // The cells within reach of any option, off the walls: free ones, and occupied ones in a wedge.
  const reach = Math.hypot(width, depth) / 2 + Math.hypot(ALONG_M, ACROSS_M) + (mayBeUnder ? depth : 0);
  const near = walls.filter(w => toSegment(cx, cy, w) < reach + WALL_NEAR_M);
  const own: { x: number; y: number; occupied: boolean }[] = [];
  for (let i = Math.floor((cx - reach) / CELL_M); i <= Math.floor((cx + reach) / CELL_M); i++)
    for (let j = Math.floor((cy - reach) / CELL_M); j <= Math.floor((cy + reach) / CELL_M); j++) {
      const x = (i + 0.5) * CELL_M, y = (j + 0.5) * CELL_M, occupied = cells.at(x, y);
      if (!occupied && !cells.free(x, y)) continue;
      if (occupied && !wedges.some(w => { const b = Math.atan2(y - w.camY, x - w.camX); return angleDiff(b, w.right) >= -WIDEN && angleDiff(w.left, b) >= -WIDEN; })) continue;
      if (near.some(w => toSegment(x, y, w) < WALL_M)) continue;
      own.push({ x, y, occupied });
    }

  // The turns: the fixed ones and the near walls' directions (the width along or across a wall).
  const turns: number[] = [], plain: number[] = [0];   // plain: the camera's turn and the walls'
  const square = Math.abs(width - depth) < 0.01, period = square ? Math.PI / 2 : Math.PI;
  const norm = (t: number) => ((t % period) + period) % period;
  const apart = (a: number, b: number) => { const d = Math.abs(a - b); return Math.min(d, period - d); };
  const add = (t: number) => { t = norm(t); if (!turns.some(u => apart(u, t) < SAME_TURN)) turns.push(t); };
  TURNS.forEach(add);
  for (const w of near.filter(w => w.long && toSegment(cx, cy, w) < WALL_NEAR_M)) {
    const along = Math.atan2(w.by - w.ay, w.bx - w.ax) - (view + Math.PI / 2);
    for (const t of [along, along + Math.PI / 2]) { add(t); plain.push(norm(t)); }
  }

  const cheap = (turn: number) => plain.some(t => apart(t, turn) < SAME_TURN);
  const optionAt = (turn: number, along: number, across: number, back: boolean): Option => {
    const ox = cx + ux * (along - (back ? depth : 0)) - uy * across, oy = cy + uy * (along - (back ? depth : 0)) + ux * across;
    const d = view + turn, dx = Math.cos(d), dy = Math.sin(d);   // the depth's direction
    let occupied = 0, free = 0;
    for (const c of own) {
      const rx = c.x - ox, ry = c.y - oy;
      if (Math.abs(rx * dx + ry * dy) > depth / 2 || Math.abs(-rx * dy + ry * dx) > width / 2) continue;
      if (c.occupied) occupied++; else free++;
    }
    return { turn, along, across, back, cx: ox, cy: oy, angle: d - Math.PI / 2, occupied, free,
             score: occupied - FREE_WEIGHT * free - MOVE_COST * Math.hypot(along, across) - (cheap(turn) ? 0 : TURN_COST) };
  };
  const camera = optionAt(0, 0, 0, false);
  const all: Option[] = [];
  const steps = (m: number) => Array.from({ length: 2 * Math.round(m / STEP_M) + 1 }, (_, k) => Math.round((k * STEP_M - m) * 100) / 100);
  for (const back of mayBeUnder ? [false, true] : [false])
    for (const turn of turns)
      for (const along of steps(ALONG_M))
        for (const across of steps(ACROSS_M)) all.push(optionAt(turn, along, across, back));
  all.sort((p, q) => q.score - p.score);
  const best = all.find(o => o.occupied >= camera.occupied + GAIN && o.score > camera.score) ?? camera;
  // For the model: the best, the camera's, then the best of each other turn and reading
  // scoring within 2 of the best. (The model may pick one the "2 more cells" rule passed by.)
  const options: Option[] = [best];
  if (camera !== best) options.push(camera);
  for (const o of all)
    if (options.length < KEPT && o.score >= best.score - KEPT_WITHIN && !options.some(p => p.turn === o.turn && p.back === o.back)) options.push(o);
  return { best, camera, options };
}
