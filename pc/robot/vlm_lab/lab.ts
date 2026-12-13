// Shared helpers for the vision-model lab (README.md): the robot server's API (a test server on a database copy),
// the model server, a boot's snapshots with the PC's corrected poses, and the camera geometry.
// Env: ROBOT_API (default http://127.0.0.1:8091, a test server), MODEL_API (http://127.0.0.1:8080), MODEL (gemma-4-31b),
// BOOT (8 hex digits, required), RECORDINGS (the test server's recordings folder, for the pictures), LAB_OUT (results).
import { readFileSync, writeFileSync, existsSync, mkdirSync } from "node:fs";
import { execFileSync } from "node:child_process";
import path from "node:path";
import { fileURLToPath } from "node:url";
import { cameraGeometry, type CameraGeometry } from "../src/objects/place.ts";
import { corrected } from "../src/correction.ts";
import type { Mounting } from "../src/mounting.ts";

export const HERE = path.dirname(fileURLToPath(import.meta.url));
export const ROBOT_API = process.env.ROBOT_API ?? "http://127.0.0.1:8091";
export const MODEL_API = (process.env.MODEL_API ?? "http://127.0.0.1:8080").replace(/\/$/, "");
export const MODEL = process.env.MODEL ?? "gemma-4-31b";
export const BOOT = process.env.BOOT ?? "";
export const RECORDINGS = process.env.RECORDINGS ?? path.join(HERE, "../recordings");
export const OUT = process.env.LAB_OUT ?? path.join(HERE, "../recordings/vlm_lab");
export const PYTHON = process.env.LAB_PYTHON ?? "python3";   // with Pillow (README.md)
if (!/^[0-9a-f]{8}$/.test(BOOT)) throw new Error("set BOOT to a boot id (8 hex digits)");
mkdirSync(path.join(OUT, "cache"), { recursive: true });

// A GET of the robot server, cached in LAB_OUT/cache (the server's answers don't change for an old boot).
export async function cached(name: string, url: string): Promise<any> {
  const f = path.join(OUT, "cache", `${BOOT}-${name}.json`);
  if (existsSync(f)) return JSON.parse(readFileSync(f, "utf8"));
  const r = await fetch(ROBOT_API + url);
  if (!r.ok) throw new Error(`${url}: ${r.status} ${await r.text()}`);
  const j = await r.json(); writeFileSync(f, JSON.stringify(j)); return j;
}
export async function camera(): Promise<CameraGeometry> { return cameraGeometry(await cached("mounting", `/api/mounting?boot=${BOOT}`) as Mounting); }
export async function lastSnapshot(): Promise<number> {
  const list = await cached("snapshots", `/api/snapshots?boot=${BOOT}`);
  const rows = Array.isArray(list) ? list : list.snapshots;
  return Math.max(...rows.map((s: any) => Number(s.sequence)));
}
// A snapshot: its row and ToF zones (s), the raw odometry pose, and the pose corrected by the PC's correction
// then (the outline maps at the boot's last snapshot list each snapshot's correction). The cell maps are drawn
// by the corrected pose.
export async function snapshot(n: number) {
  const s = await cached(`snap${n}`, `/api/snapshots/${BOOT}/${n}`);
  const last = await lastSnapshot(), o = await cached(`outline${last}`, `/api/snapshots/${BOOT}/${last}/outline`);
  const c = o.snapshots.find((x: any) => x.sequence === n)?.correction ?? { x: 0, y: 0, yaw: 0 };
  const raw = { x: s.snapshot.x, y: s.snapshot.y, yaw: s.snapshot.yaw, pitch: s.snapshot.pitch ?? 0 };
  return { s, raw, pose: corrected(c, raw), picture: path.join(RECORDINGS, s.snapshot.image) };
}
// The cell map at snapshot n (the frames before it), as a lookup of a map point's column class (snapshot.ts COLUMN).
export async function cellsOf(n: number) {
  const m = await cached(`map${n}`, `/api/snapshots/${BOOT}/${n}/map`), cells = new Map<string, number>();
  for (const t of m.tiles) { const x0 = t.tx * 20 - 10, y0 = t.ty * 20 - 10; for (let i = 0; i < 20; i++) for (let j = 0; j < 20; j++) { const c = t.columns[i * 20 + j]; if (c) cells.set(`${x0 + i},${y0 + j}`, c); } }
  const w = m.window; for (let i = 0; i < w.cellsX; i++) for (let j = 0; j < w.cellsY; j++) cells.set(`${w.originX + i},${w.originY + j}`, w.columns[i * w.cellsY + j]);
  return (x: number, y: number) => cells.get(`${Math.floor(x / 0.1)},${Math.floor(y / 0.1)}`) ?? 0;
}
// One chat turn with the model: no thinking, temperature 0 (EXP_THINKING=1 turns thinking on).
export async function chat(messages: any[], tools: any[] = [], extra: any = {}) {
  const body = { model: MODEL, messages, ...(tools.length ? { tools } : {}), temperature: 0,
                 chat_template_kwargs: { enable_thinking: process.env.EXP_THINKING === "1" }, ...extra };
  const t0 = Date.now();
  const r = await fetch(`${MODEL_API}/v1/chat/completions`, { method: "POST", headers: { "content-type": "application/json" }, body: JSON.stringify(body) });
  const j: any = await r.json(); if (!r.ok) throw new Error(JSON.stringify(j).slice(0, 400));
  return { msg: j.choices[0].message, secs: (Date.now() - t0) / 1000, usage: j.usage };
}
export const img = (png: Buffer) => ({ type: "image_url", image_url: { url: "data:image/png;base64," + png.toString("base64") } });
export const toolArgs = (m: any) => (m.tool_calls ?? []).map((c: any) => { try { return JSON.parse(c.function.arguments); } catch { return c.function.arguments; } });
// Runs one of py/*.py with the lab's Python; returns its stdout.
export const py = (script: string, ...args: string[]) => execFileSync(PYTHON, ["-I", path.join(HERE, "py", script), ...args], { encoding: "utf8" });
// A picture enlarged k times by nearest neighbour (llama.cpp then takes it as it is: README.md), as PNG bytes.
export function enlarged(picture: string, k: number): Buffer {
  if (k === 1) return readFileSync(picture);
  const out = path.join(OUT, `x${k}-${path.basename(path.dirname(picture))}-${path.basename(picture)}`);
  py("enlarge.py", picture, out, String(k)); return readFileSync(out);
}
