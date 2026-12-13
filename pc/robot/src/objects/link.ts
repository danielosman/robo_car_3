// Objects from boxes (doc/OBJECT_PLACING_PLAN.md, the MVP's M2): a boot's boxes, in
// snapshot order, each join the object they fit (the gate) or start a new one; each
// object is one rectangle on the map from all its boxes. Pure, and worked out on every
// read: nothing about objects is stored, so a change here changes every object.
//   objectsOf(sightings, camera)   the objects, and how many boxes had several in their gate
// Code measures here; the model only gave the boxes. All in the map frame: m and rad.
import { TYPICAL_SIZE, type Detection, type Label } from "./labels.ts";
import { place, type CameraGeometry, type SnapshotPoseLike } from "./place.ts";

// One box of one snapshot's detect run. pose: the snapshot's in the map frame (raw
// odometry corrected by the PC's correction then: db.ts).
export interface Sighting extends Detection { sequence: number; n: number; pose: SnapshotPoseLike }

// cx, cy: the rectangle's centre; width along its front edge; depth behind it; angle: the
// front edge's direction (place.ts Placed, left end to right end as the cameras saw it).
// sure: seen from two stands at least 20° apart (else maybe).
export interface MapObject {
  id: number; label: Label; cx: number; cy: number; width: number; depth: number; angle: number;
  sure: boolean; stands: number; sightings: { sequence: number; n: number }[];
}
export interface Linked { objects: MapObject[]; severalInGate: number }

// Left out: what moves; and lines (no depth in TYPICAL_SIZE: doors, doorways).
const MOVES = new Set<Label>(["person", "animal"]);
const DEG = Math.PI / 180;
const STAND_M = 0.10, STAND_RAD = 10 * DEG;   // snapshots this close are one stand (one pose error)
const SURE_RAD = 20 * DEG;                    // two stands' views this far apart: sure

// A box as a ray from the camera: where the camera was, its edge and middle bearings
// (map frame, left > right), the camera's distance to the front edge with its doubt, the
// width the box implies. atMost: the picture's bottom cuts the box (place.ts cut_off), so
// the object is at most d away: only a range beyond d counts against it.
interface Ray {
  sequence: number; n: number; label: Label; confidence: number; yaw: number;
  camX: number; camY: number; left: number; right: number; mid: number;
  d: number; doubt: number; atMost: boolean; width: number;
}

interface Building { rays: Ray[]; x: number; y: number; label: Label }

const angleDiff = (a: number, b: number) => Math.atan2(Math.sin(a - b), Math.cos(a - b));

function rayOf(s: Sighting, cam: CameraGeometry): Ray | null {
  const p = place(s, s.pose, cam);
  if (p.kind === null || p.distanceM === null || p.width === null) return null;  // above the horizon, too far
  const [, x1, , x2] = s.bbox;
  const bearing = (v: number) => s.pose.yaw + Math.atan2(cam.width / 2 - v / 1000 * cam.width, cam.focalPx);
  const c = Math.cos(s.pose.yaw), sn = Math.sin(s.pose.yaw), d = p.distanceM;
  return {
    sequence: s.sequence, n: s.n, label: s.label, confidence: s.confidence, yaw: s.pose.yaw,
    camX: s.pose.x + c * cam.x - sn * cam.y, camY: s.pose.y + sn * cam.x + c * cam.y,
    left: bearing(x1), right: bearing(x2), mid: bearing((x1 + x2) / 2),
    d, doubt: Math.max(0.05, 0.1 * d * d), atMost: p.floor === "cut_off", width: p.width,
  };
}

const depthOf = (label: Label, r = TYPICAL_SIZE[label].depth ?? [0, 0]) => (r[0] + r[1]) / 200;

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
  return Math.abs(rangeMiss(r, range)) < 3 * Math.hypot(r.doubt, 0.1) + depthOf(o.label) / 2;
}

// Sightings of one stand: the camera within 10 cm and 10° of the stand's first, in order.
function standsOf(rays: Ray[]): Ray[][] {
  const stands: Ray[][] = [];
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

const median = (v: number[]) => { const s = [...v].sort((p, q) => p - q), m = s.length >> 1; return s.length % 2 ? s[m] : (s[m - 1] + s[m]) / 2; };

// The rectangle: the point is its front middle; width the larger of the boxes' median and
// the label's smallest; depth the label's middle; the front edge square to the mean
// viewing direction (each camera's by its stand weight), the centre half the depth behind
// the point.
function rectangleOf(o: Building, id: number): MapObject {
  const weight = weights(o.rays);
  let vx = 0, vy = 0;
  for (const r of o.rays) { const { bearing } = seen(o, r), w = weight.get(r)!; vx += w * Math.cos(bearing); vy += w * Math.sin(bearing); }
  const view = Math.atan2(vy, vx), size = TYPICAL_SIZE[o.label], depth = depthOf(o.label);
  const stands = standsOf(o.rays), views = stands.map(([f]) => seen(o, f).bearing);
  const sure = views.some((a, i) => views.some((b, j) => j > i && Math.abs(angleDiff(a, b)) >= SURE_RAD));
  return {
    id, label: o.label, cx: o.x + Math.cos(view) * depth / 2, cy: o.y + Math.sin(view) * depth / 2,
    width: Math.max(median(o.rays.map(r => r.width)), size.width[0] / 100), depth, angle: view - Math.PI / 2,
    sure, stands: stands.length, sightings: o.rays.map(r => ({ sequence: r.sequence, n: r.n })),
  };
}

export function objectsOf(sightings: readonly Sighting[], cam: CameraGeometry): Linked {
  const objects: Building[] = [];
  let severalInGate = 0;
  const ordered = [...sightings].sort((p, q) => p.sequence - q.sequence || p.n - q.n);
  for (const s of ordered) {
    if (MOVES.has(s.label) || TYPICAL_SIZE[s.label].depth === null) continue;
    const r = rayOf(s, cam);
    if (!r) continue;
    const inside = objects.filter(o => inGate(o, r));
    if (inside.length > 1) severalInGate++;
    const best = inside.reduce<Building | null>((b, o) =>
      (b === null || Math.abs(angleDiff(seen(o, r).bearing, r.mid)) < Math.abs(angleDiff(seen(b, r).bearing, r.mid)) ? o : b), null);
    const o = best ?? { rays: [], x: 0, y: 0, label: r.label };
    if (!best) objects.push(o);
    o.rays.push(r);
    [o.x, o.y] = fuse(o.rays);
    o.label = labelOf(o.rays);
  }
  return { objects: objects.map((o, i) => rectangleOf(o, i + 1)), severalInGate };
}
