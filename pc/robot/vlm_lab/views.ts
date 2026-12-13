// views_of_area (doc/OBJECT_PLACING_PLAN.md, phase 4's tool): the snapshots whose camera saw map point (x, y): inside
// the camera's view, within range, and no blocked cell of the last snapshot's cell map on the line of sight.
// node vlm_lab/views.ts <x m> <y m> [range m, default 3]
import { camera, cellsOf, lastSnapshot, snapshot } from "./lab.ts";
const [x, y, range = 3] = process.argv.slice(2).map(Number), cam = await camera(), last = await lastSnapshot(), cell = await cellsOf(last);
const half = Math.atan2(cam.width / 2, cam.focalPx), seen: string[] = [], hidden: string[] = [];
for (let n = 1; n <= last; n++) {
  const { pose } = await snapshot(n), c = Math.cos(pose.yaw), s = Math.sin(pose.yaw);
  const cx = pose.x + c * cam.x - s * cam.y, cy = pose.y + s * cam.x + c * cam.y, dx = x - cx, dy = y - cy, r = Math.hypot(dx, dy);
  let b = Math.atan2(dy, dx) - pose.yaw; b = Math.atan2(Math.sin(b), Math.cos(b));
  if (r > range || Math.abs(b) > half) continue;
  let blocked = false;
  for (let t = 0.15; t < r - 0.2; t += 0.05) if (cell(cx + dx * t / r, cy + dy * t / r) === 1) { blocked = true; break; }
  (blocked ? hidden : seen).push(`${n} (${Math.round(r * 100)} cm, ${Math.round(b * 180 / Math.PI)}°)`);
}
console.log("in view:", seen.join(", ") || "none"); console.log("in view, something in between:", hidden.join(", ") || "none");
