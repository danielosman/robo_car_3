// One place from several sightings of one object (doc/OBJECT_PLACING_PLAN.md, phase 5): least squares over each
// sighting's direction (tight) and distance (loose: ToF ~6 cm if it is in the box and near the camera's distance,
// else the camera's, ~0.1 d^2). Prints how far each ray passes from the fused point. CAUTION: that is agreement with
// a point fitted to the same rays, not accuracy; only measured places say how right it is. Uses each box's middle
// direction, not its two edge rays.
// node vlm_lab/fuse.ts <detect_x<k>.json> <snapshot>:<index>...   env RAW=1: odometry poses; NOTOF=1: camera distances only
import { readFileSync } from "node:fs";
import { camera, snapshot } from "./lab.ts";
const [file, ...ids] = process.argv.slice(2), base = JSON.parse(readFileSync(file, "utf8")), cam = await camera();
const rows: any[] = [];
for (const id of ids) {
  const [n, k] = id.split(":").map(Number), o = base[n].objects[k], sn = await snapshot(n), pose = process.env.RAW ? sn.raw : sn.pose;
  if (!o.sizes) { console.log(id, "not placed (no floor contact): left out"); continue; }
  const bm = Math.atan2(cam.width / 2 - (o.bbox[1] + o.bbox[3]) / 2000 * cam.width, cam.focalPx), c = Math.cos(pose.yaw), s = Math.sin(pose.yaw);
  const dCam = o.sizes.distanceCm / 100, tof = !process.env.NOTOF && o.tof.length && Math.abs(o.tof[0] / 100 - dCam) < 0.35 * dCam ? o.tof[0] / 100 : null;
  rows.push({ id, cx: pose.x + c * cam.x - s * cam.y, cy: pose.y + s * cam.x + c * cam.y, th: pose.yaw + bm, d: tof ?? dCam, sd: tof ? 0.06 : Math.max(0.05, 0.1 * dCam * dCam), tof });
}
let p = [rows.reduce((a, r) => a + r.cx + r.d * Math.cos(r.th), 0) / rows.length, rows.reduce((a, r) => a + r.cy + r.d * Math.sin(r.th), 0) / rows.length];
for (let it = 0; it < 20; it++) {   // Gauss-Newton on the point
  const A = [[0, 0], [0, 0]], b = [0, 0];
  for (const r of rows) {
    const dx = p[0] - r.cx, dy = p[1] - r.cy, rng = Math.hypot(dx, dy), ux = Math.cos(r.th), uy = Math.sin(r.th);
    const terms: [number, number[], number][] = [[-uy * dx + ux * dy, [-uy, ux], 0.03 + rng * 0.035], [rng - r.d, [dx / rng, dy / rng], r.sd]];
    for (const [res, J, sg] of terms) { const w = 1 / (sg * sg); for (let i = 0; i < 2; i++) { b[i] -= w * J[i] * res; for (let j = 0; j < 2; j++) A[i][j] += w * J[i] * J[j]; } }
  }
  const det = A[0][0] * A[1][1] - A[0][1] * A[1][0];
  p = [p[0] + (A[1][1] * b[0] - A[0][1] * b[1]) / det, p[1] + (-A[1][0] * b[0] + A[0][0] * b[1]) / det];
}
for (const r of rows) console.log(r.id, `distance ${Math.round(r.d * 100)} cm (${r.tof ? "ToF" : "camera"}); the ray passes`,
  Math.round(Math.abs(-Math.sin(r.th) * (p[0] - r.cx) + Math.cos(r.th) * (p[1] - r.cy)) * 100), "cm from the fused point");
console.log("fused point (map, cm):", p.map(v => Math.round(v * 100)).join(", "));
