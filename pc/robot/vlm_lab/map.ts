// The cell map around a snapshot's robot, drawn for a model (py/render_map.py): the robot at the bottom looking up,
// 10 cm squares, a legend in words, distance rings; optional rectangles (JSON [[x,y],...] corner lists, map metres).
// node vlm_lab/map.ts <snapshot> [<map snapshot, default the last>] [rectangles JSON]
import { writeFileSync } from "node:fs";
import path from "node:path";
import { BOOT, OUT, cached, lastSnapshot, py, snapshot } from "./lab.ts";
const [n, m0, rects] = process.argv.slice(2), m = m0 ? Number(m0) : await lastSnapshot();
await cached(`map${m}`, `/api/snapshots/${BOOT}/${m}/map`);
const { pose } = await snapshot(Number(n)), out = path.join(OUT, `map-${n}-on-${m}.png`), spec = path.join(OUT, "map-spec.json");
const shapes = rects ? JSON.parse(rects).map((corners: number[][], i: number) => ({ corners, label: "ABCDEFGH"[i], rgb: [230, 0, 0] })) : [];
writeFileSync(spec, JSON.stringify({ map: path.join(OUT, "cache", `${BOOT}-map${m}.json`), robot: pose, out, size_m: 3, px_per_cell: 20, behind_m: 0.4, shapes, rays: [] }));
py("render_map.py", spec); console.log(out);
