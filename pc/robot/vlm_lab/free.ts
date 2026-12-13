// How much of each object's rectangle is free floor by the ToF (doc/OBJECT_PLACING_PLAN.md, "How a step is judged"):
// the objects at snapshot n (robot objects n on the test server) against the PC's cell map then. A chair or a table is
// mostly free (the ToF sees only legs); a solid thing (box, cabinet, shelf) mostly free is placed off or drawn too big.
// node vlm_lab/free.ts <n>
import { execFileSync } from "node:child_process";
import path from "node:path";
import { HERE, ROBOT_API, cellsOf } from "./lab.ts";
const n = Number(process.argv[2]);
const d = JSON.parse(execFileSync(path.join(HERE, "../robot"), ["objects", String(n)], { encoding: "utf8", env: { ...process.env, ROBOT_API } }));
const cell = await cellsOf(n), kinds = ["unknown", "blocked", "overhang", "no floor", "drivable", "open"];
for (const o of d.objects) {
  const a = o.angle * Math.PI / 180, cx = o.x / 100, cy = o.y / 100, w = o.width / 100, dp = o.depth / 100, count: Record<string, number> = {};
  let all = 0;
  for (let i = -0.5; i <= 0.5; i += 0.05) for (let j = -0.5; j <= 0.5; j += 0.05) {   // 21 x 21 points over the rectangle
    const k = kinds[cell(cx + Math.cos(a) * i * w + Math.sin(a) * j * dp, cy + Math.sin(a) * i * w - Math.cos(a) * j * dp)];
    count[k] = (count[k] ?? 0) + 1; all++;
  }
  const pct = (...ks: string[]) => Math.round(100 * ks.reduce((s, k) => s + (count[k] ?? 0), 0) / all);
  console.log(String(o.id).padStart(3), o.label.padEnd(8), o.how.padEnd(5), `${o.width} x ${o.depth} cm`.padEnd(12),
              `free ${pct("drivable", "open")}%, blocked ${pct("blocked", "overhang")}%, unknown ${pct("unknown", "no floor")}%`);
}
