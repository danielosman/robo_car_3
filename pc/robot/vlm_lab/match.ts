// Same object or not (doc/OBJECT_PLACING_PLAN.md, phase 4): the new sighting and the known ones zoomed in, with their
// labels, sizes and how far apart they were placed; the model answers with decide(). Sightings are <snapshot>:<index>
// into a detect.ts result.
// node vlm_lab/match.ts <detect_x<k>.json> <new> <known>[,<known>...] [<expected answer>]
import { readFileSync } from "node:fs";
import path from "node:path";
import { OUT, chat, img, py, snapshot, toolArgs } from "./lab.ts";
const [file, nw, known, truth] = process.argv.slice(2), base = JSON.parse(readFileSync(file, "utf8"));
const SYSTEM = readFileSync(path.join(import.meta.dirname, "prompts", "match.md"), "utf8");
const tools = [{ type: "function", function: { name: "decide", parameters: { type: "object", required: ["decision", "reasons"], properties: {
  decision: { type: "string", enum: ["same", "new", "ignore"] }, same_as: { type: "string", description: "The known object's id (K1, K2, ...), only for same." },
  reasons: { type: "array", items: { type: "string", enum: ["same_shape", "same_parts", "same_size", "same_place", "different_shape", "different_size", "different_place", "not_an_object", "unsure"] } },
  note: { type: "string" } } } } }];
const sighting = async (id: string) => { const [n, k] = id.split(":").map(Number), o = base[n].objects[k], f = path.join(OUT, `crop-${n}-${k}.png`);
  py("overlay.py", (await snapshot(n)).picture, f, "4", "1", JSON.stringify([{ bbox: o.bbox, rgb: [255, 0, 0] }])); return { o, png: readFileSync(f) }; };
const about = (o: any) => `${o.label}, seen ${o.sizes?.distanceCm ?? "?"} cm from the camera, about ${o.sizes?.widthCm ?? "?"} cm wide and ${o.sizes?.heightCm ?? "?"} cm tall`;
const a = await sighting(nw), parts: any[] = [{ type: "text", text: `NEW sighting: ${about(a.o)}.` }, img(a.png)];
for (const [i, id] of known.split(",").entries()) {
  const b = await sighting(id), apart = Math.round(Math.hypot(a.o.cx - b.o.cx, a.o.cy - b.o.cy) * 100);
  parts.push({ type: "text", text: `KNOWN object K${i + 1}: ${about(b.o)}. Placed ${apart} cm from the new sighting.` }, img(b.png));
}
parts.push({ type: "text", text: "Is the new sighting one of the known objects? Answer with decide." });
const r = await chat([{ role: "system", content: SYSTEM }, { role: "user", content: parts }], tools, { tool_choice: "required" });
console.log(nw, "vs", known, truth ? `(expected: ${truth})` : "", "→", JSON.stringify(toolArgs(r.msg)[0] ?? r.msg.content), `${r.secs}s`);
