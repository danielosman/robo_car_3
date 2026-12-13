// robot detect's session (objects/session.ts, the same prompt and checks) on pictures enlarged k times, each box placed
// by the PC's corrected pose, with the sizes it implies and the ToF in its direction (measure.ts). Results add to
// LAB_OUT/detect_x<k>.json, keyed by snapshot.
// node vlm_lab/detect.ts <k> <snapshot>...
import { readFileSync, writeFileSync, existsSync } from "node:fs";
import path from "node:path";
import { detectObjects, promptFor } from "../src/objects/session.ts";
import { openAiChat } from "../src/objects/model.ts";
import { place } from "../src/objects/place.ts";
import { MODEL, MODEL_API, OUT, camera, snapshot, enlarged } from "./lab.ts";
import { sizes, tofInBox } from "./measure.ts";
const [k, ...list] = process.argv.slice(2).map(Number);
const model = openAiChat(MODEL_API, MODEL), prompt = promptFor(MODEL), cam = await camera();
const file = path.join(OUT, `detect_x${k}.json`), all = existsSync(file) ? JSON.parse(readFileSync(file, "utf8")) : {};
for (const n of list) {
  const { s, pose, picture } = await snapshot(n), t0 = Date.now();
  const r = await detectObjects(model, enlarged(picture, k), { thinking: process.env.EXP_THINKING === "1", reasoningBudget: null, prompt });
  if (r.result !== "ok") { console.log(n, "failed:", r.why); continue; }
  all[n] = { pose, secs: (Date.now() - t0) / 1000, objects: r.detections.map(d => {
    const p = place(d, pose, cam), sz = sizes(d.bbox, pose.pitch, cam);
    return { ...d, floor: p.floor, cx: p.cx, cy: p.cy, angle: p.angle, sizes: sz, tof: sz ? tofInBox(d.bbox, s, cam, sz.heightCm) : [] };
  }) };
  console.log(n, `${all[n].secs}s`, all[n].objects.map((o: any) => `${o.label} ${o.confidence}% ${o.sizes ? `${o.sizes.distanceCm} cm, ${o.sizes.widthCm} x ${o.sizes.heightCm}` : o.floor}, ToF ${o.tof.slice(0, 3).join(",") || "-"}`).join(" | "));
  writeFileSync(file, JSON.stringify(all, null, 1));
}
