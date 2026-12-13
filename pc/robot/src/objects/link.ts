// Objects from boxes (doc/OBJECT_PLACING_PLAN.md, the MVP's M2): a boot's boxes, in
// snapshot order, each join the object they fit (the gate) or start a new one; each
// object is one rectangle on the map from all its boxes. Pure, and worked out on every
// read: nothing about objects is stored, so a change here changes every object.
//   objectsOf(sightings, camera, world)   the objects, and how many boxes had several in their gate;
//                                         world.blocked: the PC's cell map, to fit each rectangle to the ToF's
//                                         cells (fit.ts); world.walls: the outline map's walls (not the objects' cells);
//                                         world.looks: where the camera looked, to count each object's misses
// Code measures here; the model only gave the boxes. All in the map frame: m and rad.
import { TYPICAL_SIZE, type Detection, type Label } from "./labels.ts";
import { place, type CameraGeometry, type SnapshotPoseLike } from "./place.ts";
import type { Blocked } from "../maps/cell_map.ts";
import { fitOf, type Option, type Segment } from "./fit.ts";

// One box of one snapshot's detect run. pose: the snapshot's in the map frame (raw
// odometry corrected by the PC's correction then: db.ts).
export interface Sighting extends Detection { sequence: number; n: number; pose: SnapshotPoseLike }

// cx, cy: the rectangle's centre; width along its front edge; depth behind it; angle: the
// front edge's direction (place.ts Placed, left end to right end as the cameras saw it).
// sure: seen from two stands at least 20° apart (else maybe). fit: how the rectangle was
// fitted to the ToF's cells (fit.ts: the best option; turn 0, along 0, across 0: the camera's),
// and unconfirmed: the ToF sees mostly free floor there (a solid thing over 80 % free; a
// see-through one, a chair or table, without one occupied cell). options: the best of each
// turn and reading, for the model to pick (step 3b). missed: the stands whose camera
// saw its place, close and clear, and found nothing there (missesOf); missedSince: those
// after its last sighting (lastSeen, a snapshot).
export interface MapObject {
  id: number; label: Label; cx: number; cy: number; width: number; depth: number; angle: number;
  sure: boolean; stands: number; sightings: { sequence: number; n: number }[];
  fit: Option; unconfirmed: boolean; options: Option[];
  unasked: boolean;  // a "same object?" question about it isn't answered yet
  missed: number; missedSince: number; lastSeen: number;
}

// A snapshot detect ran on (ok): where the camera looked, the pose in the map frame.
export interface Look { sequence: number; pose: SnapshotPoseLike }

// What objectsOf may know of the world besides the boxes: the PC's cell map's blocked and
// overhang columns, in the map frame (maps/cell_map.ts blockedIn); the snapshots detect ran
// on, with or without boxes (none: no misses).
// same: the model's answers to "are these the same object?" (step 4a, stored: db.ts), by the
// question's key (sameKey).
export interface World { blocked?: Blocked; walls?: readonly Segment[]; looks?: readonly Look[]; same?: ReadonlyMap<string, SameAnswer> }

// Step 4a: two objects that may be one (their rectangles within 50 cm), asked of the model
// (objects/same.ts) and its answer stored. key: each side's sightings (snapshot:n, sorted),
// the two sides sorted, so a new sighting of either makes it a new question. Each side: its
// label and size, and its two best views (nearest not cut at a side, then the most different
// direction) for the pictures. apart: how far apart code placed them (m).
export interface QuestionSide { label: Label; width: number; depth: number; views: { sequence: number; n: number; bbox: Detection["bbox"]; d: number }[] }
export interface SameQuestion { key: string; sides: [QuestionSide, QuestionSide]; apart: number }
// The answer: same or not; the label the model sees for each side (in the key's order), or null.
export interface SameAnswer { same: boolean; labels: [Label | null, Label | null] }
// leftOut: boxes placed on the floor that made no object: narrow (under 15 cm, in no object's
// gate), far (2.5-5 m; boxes farther or above the horizon aren't placed at all).
// questions: those not answered yet (robot objects_ask asks them).
export interface Linked { objects: MapObject[]; severalInGate: number; leftOut: { narrow: number; far: number }; questions: SameQuestion[] }
export const NOTHING_LINKED: Readonly<Linked> = Object.freeze({ objects: [], severalInGate: 0, leftOut: Object.freeze({ narrow: 0, far: 0 }), questions: [] });

// Left out: what moves; and lines (no depth in TYPICAL_SIZE: doors, doorways).
const MOVES = new Set<Label>(["person", "animal"]);
// The ToF sees these well (a pot down to the floor): mostly free floor under one is a doubt.
// Not chairs or tables (see-through: legs only) or objects (unknown).
const SOLID = new Set<Label>(["box", "cabinet", "shelf", "sofa", "plant"]);
const NOTHING_BLOCKED: Blocked = { at: () => false, free: () => false, near: () => [] };
const UNCONFIRMED_FREE = 0.8;      // a solid thing's rectangle over this share free: unconfirmed
// A box cut at the top (ymin this close to it) and nearer than UNDER_M may be of a thing
// the robot is under (a table, not a solid thing): its bottom edge may be the thing's back
// (fit.ts offers both).
const TOP_CUT = 5, UNDER_M = 1.5;
const DEG = Math.PI / 180;
const STAND_M = 0.10, STAND_RAD = 10 * DEG;   // snapshots this close are one stand (one pose error)
const SURE_RAD = 20 * DEG;                    // two stands' views this far apart: sure
// A box narrower than this (a leg) never starts an object; one further than this never links (its distance too rough).
const NARROW_M = 0.15, FAR_M = 2.5;
const PART_M = 0.1;  // a narrow box joins an object whose rectangle, grown this much each side, its ray passes through
// A miss: the point this far inside the view's sides, this near and far, the line of sight
// clear from this far out to this short of it, looked at every 5 cm.
const MISS_EDGE = 5 * DEG, MISS_NEAR_M = 0.4, MISS_FAR_M = 2.5, SIGHT_FROM_M = 0.15, SIGHT_SHORT_M = 0.2, SIGHT_STEP_M = 0.05;

// A box as a ray from the camera: where the camera was, its edge and middle bearings
// (map frame, left > right), the camera's distance to the front edge with its doubt, the
// width the box implies. atMost: the picture's bottom cuts the box (place.ts cut_off), so
// the object is at most d away: only a range beyond d counts against it. narrow: under 15 cm
// (a leg, a sliver): it only joins an object and leaves its point, size and label alone.
interface Ray {
  sequence: number; n: number; label: Label; confidence: number; yaw: number;
  camX: number; camY: number; left: number; right: number; mid: number;
  d: number; doubt: number; atMost: boolean; width: number; narrow: boolean; topCut: boolean;
  bbox: Detection["bbox"];
}

interface Building { rays: Ray[]; x: number; y: number; label: Label }

const angleDiff = (a: number, b: number) => Math.atan2(Math.sin(a - b), Math.cos(a - b));

// Where the camera was, in the map frame.
function cameraAt(pose: SnapshotPoseLike, cam: CameraGeometry): Camera {
  const c = Math.cos(pose.yaw), s = Math.sin(pose.yaw);
  return { camX: pose.x + c * cam.x - s * cam.y, camY: pose.y + s * cam.x + c * cam.y, yaw: pose.yaw };
}

function rayOf(s: Sighting, cam: CameraGeometry): Ray | null {
  const p = place(s, s.pose, cam);
  if (p.distanceM === null || p.width === null) return null;  // above the horizon, too far
  const [, x1, , x2] = s.bbox;
  const bearing = (v: number) => s.pose.yaw + Math.atan2(cam.width / 2 - v / 1000 * cam.width, cam.focalPx);
  const d = p.distanceM;
  return {
    sequence: s.sequence, n: s.n, label: s.label, confidence: s.confidence, ...cameraAt(s.pose, cam),
    left: bearing(x1), right: bearing(x2), mid: bearing((x1 + x2) / 2),
    d, doubt: Math.max(0.05, 0.1 * d * d), atMost: p.floor === "cut_off", width: p.width, narrow: p.width < NARROW_M,
    topCut: s.bbox[0] <= TOP_CUT, bbox: s.bbox,
  };
}

// The rays that shape an object (its point, size and label): all but the narrow ones.
const wide = (rays: Ray[]) => rays.filter(r => !r.narrow);
const median = (v: number[]) => { const s = [...v].sort((p, q) => p - q), m = s.length >> 1; return s.length % 2 ? s[m] : (s[m - 1] + s[m]) / 2; };
const clamp = (v: number, [low, high]: [number, number]) => Math.min(Math.max(v, low), high);

// The rectangle's size: width the larger of the boxes' median and the label's smallest;
// depth that width within the label's depth range (a chair 45 wide is 45 deep, a sofa 150
// wide 100 deep, a 5 cm object 5 deep). The gate and the rectangle both use it.
function sizeOf(o: Building): { width: number; depth: number } {
  const size = TYPICAL_SIZE[o.label], width = Math.max(median(wide(o.rays).map(r => r.width)), size.width[0] / 100);
  return { width, depth: clamp(width, (size.depth ?? [0, 0]).map(v => v / 100) as [number, number]) };
}

// How far the range is from the box's distance; a cut-off box only counts beyond its d.
const rangeMiss = (r: Ray, range: number) => (r.atMost ? Math.max(0, range - r.d) : range - r.d);

// The object's point seen from the ray's camera: its bearing and range.
function seen(o: Building, r: Ray) {
  return { bearing: Math.atan2(o.y - r.camY, o.x - r.camX), range: Math.hypot(o.x - r.camX, o.y - r.camY) };
}

// Inside the gate: the point's bearing within the box's edges, widened by 3° + atan(0.3 / range)
// each side; its range near the box's distance.
function inGate(o: Building, r: Ray): boolean {
  if (o.rays.some(x => x.sequence === r.sequence)) return false;  // two boxes of one picture are two objects
  const { bearing, range } = seen(o, r), widen = 3 * DEG + Math.atan(0.3 / Math.max(range, 1e-6));
  if (angleDiff(bearing, r.right) < -widen || angleDiff(r.left, bearing) < -widen) return false;
  return Math.abs(rangeMiss(r, range)) < 3 * Math.hypot(r.doubt, 0.1) + sizeOf(o).depth / 2;
}

// A narrow box (a leg) is part of an object when its ray passes through the object's
// rectangle (shapeOf, before any ToF move), grown 10 cm each side, within the box's distance
// doubt around its d (a cut-off box: anywhere nearer than d). Its own picture may hold the
// object's box too.
function partOf(o: Building, r: Ray): boolean {
  const { cx, cy, view, width, depth } = shapeOf(o), ux = Math.cos(view), uy = Math.sin(view);
  const spread = Math.hypot(r.doubt, 0.1), from = r.atMost ? 0 : Math.max(0, r.d - spread), to = r.d + spread;
  for (let t = from; t <= to; t += 0.05) {
    const dx = r.camX + Math.cos(r.mid) * t - cx, dy = r.camY + Math.sin(r.mid) * t - cy;
    if (Math.abs(dx * ux + dy * uy) <= depth / 2 + PART_M && Math.abs(-dx * uy + dy * ux) <= width / 2 + PART_M) return true;
  }
  return false;
}

// Sightings of one stand: the camera within 10 cm and 10° of the stand's first, in order.
type Camera = { camX: number; camY: number; yaw: number };
function standsOf<T extends Camera>(rays: T[]): T[][] {
  const stands: T[][] = [];
  for (const r of rays) {
    const s = stands.find(([f]) => Math.hypot(r.camX - f.camX, r.camY - f.camY) <= STAND_M && Math.abs(angleDiff(r.yaw, f.yaw)) <= STAND_RAD);
    if (s) s.push(r); else stands.push([r]);
  }
  return stands;
}

// Each sighting's weight: 1 / (how many in its stand), so a stand counts once.
function weights(rays: Ray[]): Map<Ray, number> {
  const weight = new Map<Ray, number>();
  for (const s of standsOf(rays)) for (const r of s) weight.set(r, 1 / s.length);
  return weight;
}

// The least-squares point of the rays (vlm_lab/fuse.ts): each ray's sideways miss with
// doubt 0.03 + 0.035 × range, each distance with its doubt, each by its stand weight.
// Gauss-Newton, 20 rounds, from the mean of the single points.
function fuse(rays: Ray[]): [number, number] {
  const weight = weights(rays);
  let x = 0, y = 0;
  for (const r of rays) { x += (r.camX + r.d * Math.cos(r.mid)) / rays.length; y += (r.camY + r.d * Math.sin(r.mid)) / rays.length; }
  for (let round = 0; round < 20; round++) {
    let a = 0, b = 0, c = 0, gx = 0, gy = 0;  // the normal equations [a b; b c] [dx dy] = [gx gy]
    for (const r of rays) {
      const dx = x - r.camX, dy = y - r.camY, range = Math.hypot(dx, dy);
      if (range < 1e-6) continue;
      const ux = Math.cos(r.mid), uy = Math.sin(r.mid), w = weight.get(r)!;
      const terms: [number, number, number, number][] = [[-uy * dx + ux * dy, -uy, ux, 0.03 + 0.035 * range]];  // sideways miss
      if (!r.atMost || range > r.d) terms.push([rangeMiss(r, range), dx / range, dy / range, r.doubt]);      // distance (a cut-off box: only beyond it)
      for (const [res, jx, jy, sd] of terms) {
        const k = w / (sd * sd);
        a += k * jx * jx; b += k * jx * jy; c += k * jy * jy; gx -= k * jx * res; gy -= k * jy * res;
      }
    }
    const det = a * c - b * b;
    if (Math.abs(det) < 1e-12) break;
    x += (c * gx - b * gy) / det; y += (a * gy - b * gx) / det;
  }
  return [x, y];
}

// The label with the largest sum of confidence / (1 + distance).
function labelOf(rays: Ray[]): Label {
  const votes = new Map<Label, number>();
  for (const r of rays) votes.set(r.label, (votes.get(r.label) ?? 0) + r.confidence / (1 + r.d));
  return [...votes].reduce((best, v) => (v[1] > best[1] ? v : best))[0];
}

// The object's misses: the looks after its first box, not one of its own, whose camera saw
// its (unmoved) point: inside the view less 5° each side, 0.4-2.5 m away, no blocked cell
// on the line of sight from 0.15 m out to 0.2 m short of it (short of its front once fitted
// nearer onto the ToF's cells: its own cells don't hide it), and none of that snapshot's
// boxes inside its gate. Counted by stand, in all and after its last sighting.
function missesOf(o: Building, nearer: number, world: World, boxes: Map<number, Ray[]>, cam: CameraGeometry) {
  const seen = new Set(o.rays.map(r => r.sequence)), first = Math.min(...seen), last = Math.max(...seen);
  const half = Math.atan2(cam.width / 2, cam.focalPx) - MISS_EDGE, blocked = world.blocked ?? NOTHING_BLOCKED;
  const misses: (Camera & { sequence: number })[] = [];
  for (const l of world.looks ?? []) {
    if (l.sequence <= first || seen.has(l.sequence)) continue;
    const at = cameraAt(l.pose, cam), dx = o.x - at.camX, dy = o.y - at.camY, range = Math.hypot(dx, dy);
    if (range < MISS_NEAR_M || range > MISS_FAR_M || Math.abs(angleDiff(Math.atan2(dy, dx), l.pose.yaw)) > half) continue;
    let clear = true;
    for (let t = SIGHT_FROM_M; t < range - SIGHT_SHORT_M - nearer && clear; t += SIGHT_STEP_M) clear = !blocked.at(at.camX + dx * t / range, at.camY + dy * t / range);
    if (!clear || (boxes.get(l.sequence) ?? []).some(r => inGate(o, r))) continue;
    misses.push({ ...at, sequence: l.sequence });
  }
  return { missed: standsOf(misses).length, missedSince: standsOf(misses.filter(m => m.sequence > last)).length, lastSeen: last };
}

// The object's rectangle from its wide boxes (narrow ones never shape it): the mean view
// (each stand counting once), its front edge's middle at the point, square to that view.
function shapeOf(o: Building): { cx: number; cy: number; view: number; width: number; depth: number } {
  const rays = wide(o.rays), weight = weights(rays);
  let vx = 0, vy = 0;
  for (const r of rays) { const { bearing } = seen(o, r), w = weight.get(r)!; vx += w * Math.cos(bearing); vy += w * Math.sin(bearing); }
  const view = Math.atan2(vy, vx), { width, depth } = sizeOf(o);
  return { cx: o.x + Math.cos(view) * depth / 2, cy: o.y + Math.sin(view) * depth / 2, view, width, depth };
}

function rectangleOf(o: Building, id: number, world: World, boxes: Map<number, Ray[]>, cam: CameraGeometry): Omit<MapObject, "unasked"> {
  const { cx, cy, view, width, depth } = shapeOf(o);
  const stands = standsOf(wide(o.rays)), views = stands.map(([f]) => seen(o, f).bearing);
  const sure = views.some((a, i) => views.some((b, j) => j > i && Math.abs(angleDiff(a, b)) >= SURE_RAD));
  // Fitted to the ToF's cells (fit.ts); the gate kept the unfitted point.
  const wedges = wide(o.rays), mayBeUnder = !SOLID.has(o.label) && wedges.some(r => r.topCut && r.d < UNDER_M);
  const { best, options } = fitOf({ cx, cy, view, width, depth }, wedges, world.blocked ?? NOTHING_BLOCKED, world.walls ?? [], mayBeUnder);
  const known = best.occupied + best.free;
  const unconfirmed = SOLID.has(o.label) ? known > 0 && best.free / known > UNCONFIRMED_FREE : best.occupied === 0 && best.free > 0;
  const nearer = Math.max(0, (best.back ? depth : 0) - best.along);
  return {
    id, label: o.label, cx: best.cx, cy: best.cy, width, depth, angle: best.angle,
    sure, stands: stands.length, sightings: o.rays.map(r => ({ sequence: r.sequence, n: r.n })),
    fit: best, unconfirmed, options, ...missesOf(o, nearer, world, boxes, cam),
  };
}

export function objectsOf(sightings: readonly Sighting[], cam: CameraGeometry, world: World = {}): Linked {
  const objects: Building[] = [], leftOut = { narrow: 0, far: 0 };
  let severalInGate = 0;
  const ordered = [...sightings].sort((p, q) => p.sequence - q.sequence || p.n - q.n), boxes = new Map<number, Ray[]>();
  // The object the ray belongs to: of those whose gate it is in (a narrow ray: whose rectangle
  // holds it), the one nearest its middle bearing.
  const best = (r: Ray) => {
    const inside = objects.filter(o => (r.narrow ? partOf(o, r) : inGate(o, r)));
    if (inside.length > 1 && !r.narrow) severalInGate++;
    return inside.reduce<Building | null>((b, o) =>
      (b === null || Math.abs(angleDiff(seen(o, r).bearing, r.mid)) < Math.abs(angleDiff(seen(b, r).bearing, r.mid)) ? o : b), null);
  };
  const join = (o: Building, r: Ray) => { o.rays.push(r); if (!r.narrow) { [o.x, o.y] = fuse(wide(o.rays)); o.label = labelOf(wide(o.rays)); } };
  const narrow: Ray[] = [];
  for (const s of ordered) {
    if (MOVES.has(s.label) || TYPICAL_SIZE[s.label].depth === null) continue;
    const r = rayOf(s, cam);
    if (!r) continue;
    if (r.d > FAR_M) { leftOut.far++; continue; }   // nor does it count as seeing anything (missesOf)
    boxes.set(r.sequence, [...boxes.get(r.sequence) ?? [], r]);
    if (r.narrow) { narrow.push(r); continue; }
    const o = best(r);
    if (o) join(o, r);
    else { const fresh = { rays: [], x: 0, y: 0, label: r.label }; objects.push(fresh); join(fresh, r); }
  }
  // Narrow boxes (a leg, a sliver) only join an object the wider boxes made, within its rectangle.
  for (const r of narrow) {
    const o = best(r);
    if (o) join(o, r); else leftOut.narrow++;
  }
  const questions = joinBySame(objects, world.same ?? new Map());
  const open = new Set(questions.flatMap(q => q.objects));
  return { objects: objects.map((o, i) => ({ ...rectangleOf(o, i + 1, world, boxes, cam), unasked: open.has(o) })),
           severalInGate, leftOut, questions: questions.map(q => q.question) };
}

// The wide sightings' keys (snapshot:n), sorted (narrow ones never shape an object); a
// question's key: its two sides' keys, sorted.
const keysOf = (o: Building) => wide(o.rays).map(r => `${r.sequence}:${r.n}`).sort();
export const sameKey = (a: readonly string[], b: readonly string[]) => [a.join(","), b.join(",")].sort().join("|");

const SAME_NEAR_M = 0.5, SAME_ASKED = 3;
// Applies the model's "same object?" answers. An answer applies to two objects when each of
// its sides' sightings all belong to one of them (so it holds when an object gains sightings or
// is joined with another). The objects it called the same are joined (in place), until no
// answer joins more; then each object takes the label the model saw most often for a side
// within it (a tie: the boxes' own vote among the tied, else the first answer's). The
// questions not answered yet: each object with its nearest (up to 3) whose rectangles are
// within 50 cm (centre distance less their mean half sizes) and no answer applies to them.
function joinBySame(objects: Building[], answers: ReadonlyMap<string, SameAnswer>): { question: SameQuestion; objects: Building[] }[] {
  const stored = [...answers].map(([key, answer]) => ({ sides: key.split("|").map(side => side.split(",")), answer }));
  const holds = (o: Building, side: string[]) => { const mine = new Set(o.rays.map(r => `${r.sequence}:${r.n}`)); return side.every(k => mine.has(k)); };
  const answerFor = (a: Building, b: Building) =>
    stored.find(({ sides: [p, q] }) => (holds(a, p) && holds(b, q)) || (holds(a, q) && holds(b, p)))?.answer;
  for (let joined = true; joined;) {
    joined = false;
    for (const a of objects) {
      const b = objects.find(b => b !== a && answerFor(a, b)?.same);
      if (!b) continue;
      a.rays.push(...b.rays);
      [a.x, a.y] = fuse(wide(a.rays));
      a.label = labelOf(wide(a.rays));
      objects.splice(objects.indexOf(b), 1);
      joined = true;
      break;
    }
  }
  for (const o of objects) {
    const votes = new Map<Label, number>();
    for (const { sides, answer } of stored)
      sides.forEach((side, i) => { const label = answer.labels[i]; if (label && holds(o, side)) votes.set(label, (votes.get(label) ?? 0) + 1); });
    if (!votes.size) continue;
    const most = Math.max(...votes.values()), tied = [...votes].filter(([, n]) => n === most).map(([l]) => l);
    o.label = tied.includes(o.label) ? o.label : tied[0];
  }
  const shapes = new Map(objects.map(o => [o, shapeOf(o)]));
  const gap = (a: Building, b: Building) => {
    const p = shapes.get(a)!, q = shapes.get(b)!;
    return Math.hypot(p.cx - q.cx, p.cy - q.cy) - (p.width + p.depth) / 4 - (q.width + q.depth) / 4;
  };
  const open: { question: SameQuestion; objects: Building[] }[] = [], keys = new Set<string>();
  for (const a of objects)
    for (const b of objects.filter(b => b !== a && gap(a, b) <= SAME_NEAR_M).sort((b, c) => gap(a, b) - gap(a, c)).slice(0, SAME_ASKED)) {
      const key = sameKey(keysOf(a), keysOf(b));
      if (keys.has(key) || answerFor(a, b)) continue;
      keys.add(key);
      const [first, second] = keysOf(a).join(",") < keysOf(b).join(",") ? [a, b] : [b, a], p = shapes.get(a)!, q = shapes.get(b)!;
      open.push({ objects: [a, b], question: { key, sides: [sideOf(first), sideOf(second)], apart: Math.hypot(p.cx - q.cx, p.cy - q.cy) } });
    }
  return open;
}

// A side of a question: the object's label, size and two best views.
function sideOf(o: Building): QuestionSide {
  const rays = wide(o.rays), uncut = (r: Ray) => r.bbox[1] > TOP_CUT && r.bbox[3] < 1000 - TOP_CUT;
  const first = [...rays].sort((p, q) => Number(uncut(q)) - Number(uncut(p)) || p.d - q.d)[0];
  const rest = rays.filter(r => r.sequence !== first.sequence);
  const second = rest.sort((p, q) => Math.abs(angleDiff(q.mid, first.mid)) - Math.abs(angleDiff(p.mid, first.mid)))[0];
  const { width, depth } = sizeOf(o);
  return { label: o.label, width, depth, views: [first, ...(second ? [second] : [])].map(r => ({ sequence: r.sequence, n: r.n, bbox: r.bbox, d: r.d })) };
}
