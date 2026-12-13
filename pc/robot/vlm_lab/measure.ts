// What a box implies (vlm_lab): distance, width and height through the camera's geometry, and the ToF zones in its
// direction. bbox: [ymin, xmin, ymax, xmax] on 0-1000 (objects/labels.ts).
import { floorPoint, type CameraGeometry } from "../src/objects/place.ts";

export function sizes(bbox: number[], pitch: number, cam: CameraGeometry) {
  const [y1, x1, y2, x2] = bbox, px = (v: number) => v / 1000 * cam.width, py = (v: number) => v / 1000 * cam.height;
  const a = floorPoint(px(x1), py(y2), pitch, cam), b = floorPoint(px(x2), py(y2), pitch, cam), m = floorPoint(px((x1 + x2) / 2), py(y2), pitch, cam);
  if (!a || !b || !m) return null;                                      // the bottom edge doesn't look down at the floor
  const d = Math.hypot(m[0] - cam.x, m[1] - cam.y), t = pitch + cam.tiltRad;
  const top = cam.z + d * Math.tan(Math.atan2(cam.height / 2 - py(y1), cam.focalPx) + t);
  return { distanceCm: Math.round(d * 100), widthCm: Math.round(Math.hypot(b[0] - a[0], b[1] - a[1]) * 100), heightCm: Math.round(top * 100),
           cut: { top: y1 <= 5, bottom: y2 >= 995, left: x1 <= 5, right: x2 >= 995 } };
}

// The ToF's sure zones between the box's left and right edges, hitting 2 cm up to the box's height: their distances
// from the camera along the floor (cm), nearest first. LIMIT: it checks the direction and height, not the zone's row
// in the picture, so a far box's list holds the wall behind it (doc/OBJECT_PLACING_PLAN.md, phase 2: to do properly).
export function tofInBox(bbox: number[], snap: any, cam: CameraGeometry, heightCm: number, tof = { x: 0.032, y: -0.026 }) {
  const s = snap.snapshot, [, x1, , x2] = bbox, bear = (v: number) => Math.atan2(cam.width / 2 - v / 1000 * cam.width, cam.focalPx);
  const left = bear(x1), right = bear(x2), out: number[] = [];
  for (const z of snap.zones) {
    if (z.kind !== "sure" || z.x == null) continue;
    const dx = z.x - s.tof_x, dy = z.y - s.tof_y, c = Math.cos(-s.tof_yaw), si = Math.sin(-s.tof_yaw);
    const rx = c * dx - si * dy + tof.x, ry = si * dx + c * dy + tof.y, b = Math.atan2(ry - cam.y, rx - cam.x);
    if (b > left || b < right || z.z < 0.02 || z.z * 100 > Math.max(heightCm, 10)) continue;
    out.push(Math.round(Math.hypot(rx - cam.x, ry - cam.y) * 100));
  }
  return out.sort((p, q) => p - q);
}
