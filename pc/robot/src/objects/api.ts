// robot detect, detect_all, detect_save and objects (doc/OBJECT_PLACING_PLAN.md; before it doc/OBJECTS_PLAN.md): they run at once, as the
// reads do (api/reads.ts), on any snapshot of the newest boot, with or without the robot.
//   detect [n] [--no-thinking] [--reasoning-budget=N]
//                               the picture to the vision model (session.ts), then saved
//                               as detect_save saves; Gemma gets it enlarged 4.8× (session.ts)
//   detect_all [--from=n]       detect --no-thinking on every snapshot of the newest boot
//                               without a run yet, one JSON line each as it ends, then the sum
//   detect_save <n> --by=<name> '<json>'
//                               boxes found elsewhere (an outside agent that read
//                               robot camera n): checked (labels.ts), saved replacing the
//                               snapshot's earlier run (db.ts)
//   objects [n] [--transcript]  the snapshot's run and boxes, and the boot's objects up to
//                               it, worked out from the boxes (db.ts objectsAt, link.ts)
// Answers in the API's units: cm and degrees; the boxes as the model gave them, on 0-1000.
import { readFile } from "node:fs/promises";
import path from "node:path";
import { ReadError, StreamedAnswer, findSnapshot, type ApiContext, type Read } from "../api/reads.ts";
import { yawDeg } from "../api/answers.ts";
import { checkReport } from "./labels.ts";
import { MODEL, ModelError, REASONING_BUDGET, parseBudget } from "./model.ts";
import { PROMPT_VERSION, detectObjects, promptFor } from "./session.ts";
import { objectsAt, runOf, saveRun, transcriptOf, type StoredBox } from "./db.ts";
import type { MapObject } from "./link.ts";

const cm = (m: number | null) => (m === null ? null : Math.round(m * 100));

// bbox: y first on 0-1000 (labels.ts); distance: cm from the camera to its front edge.
const boxOut = (b: StoredBox) => ({ label: b.label, confidence: b.confidence, bbox: b.bbox, floor: b.floor, distance: cm(b.distance) });

// An object on the map: its centre, size and the front edge's angle in the map's cm and
// degrees; the snapshots its boxes came from.
const objectOut = (o: MapObject) => ({
  id: o.id, label: o.label, x: cm(o.cx), y: cm(o.cy), width: cm(o.width), depth: cm(o.depth), angle: yawDeg(o.angle),
  how: o.sure ? "sure" : "maybe", stands: o.stands, snapshots: [...new Set(o.sightings.map(s => s.sequence))],
});

type SnapshotId = Awaited<ReturnType<typeof findSnapshot>>;

// The snapshot's picture file; refused without a picture, or without a pose (its boxes
// couldn't be placed).
async function snapshotForDetect(ctx: ApiContext, id: SnapshotId) {
  const [row] = await ctx.store.query(`SELECT image, x FROM snapshots WHERE snapshot_id = '${id.boot}-${id.sequence}'`);
  if (!row?.image) throw new ReadError(`snapshot ${id.sequence} has no picture`);
  if (row.x === null) throw new ReadError(`snapshot ${id.sequence} has no pose (PicoB not connected), so nothing can be placed`);
  return path.join(ctx.recordingsDirectory, String(row.image));
}

// The vision model's name; refused (503) if none is set up or its prompt is unknown.
function visionModel(ctx: ApiContext): string {
  if (!ctx.chat) throw new ReadError("no vision model set up (MODEL_API)", 503);
  const model = ctx.modelName ?? MODEL;
  try { promptFor(model); } catch (err) { throw new ReadError((err as Error).message, 503); }
  return model;
}

// One detection: the picture to the model (enlarged for Gemma: session.ts), the boxes
// saved as detect_save saves them.
async function detectOne(ctx: ApiContext, id: SnapshotId, model: string, opts: { thinking: boolean; reasoningBudget: number | null }) {
  const prompt = promptFor(model), file = await snapshotForDetect(ctx, id);
  const raw = await readFile(file), started = Date.now();  // the camera's picture: the session enlarges it for Gemma
  let session;
  try { session = await detectObjects(ctx.chat!, raw, { ...opts, prompt }); }
  catch (err) {
    if (err instanceof ModelError) throw new ReadError(err.message, 502);
    throw err;
  }
  return detectSave(ctx, id, {
    objects: session.result === "ok" ? session.detections : [], by: model, promptVersion: PROMPT_VERSION, ...opts,
    seconds: Math.round((Date.now() - started) / 100) / 10, turns: session.turns, transcript: session.transcript,
    result: session.result, why: session.result === "failed" ? session.why : null,
  });
}

const usage = (args: string[], u: string) => { if (args.length > 1) throw new ReadError(`usage: robot ${u}`, 400); };

// What detect_save saves: the boxes as report_objects takes them, who found them, and
// how. detect fills in everything; from the CLI only objects and by come, the rest null.
export interface DetectSave {
  objects: unknown;               // [{"label": ..., "bbox": [ymin, xmin, ymax, xmax], "confidence": 0-100}, ...]
  by: string;                     // the model, or the outside agent (--by)
  promptVersion: number | null; thinking: boolean | null; seconds: number | null; turns: number | null;
  reasoningBudget: number | null;  // the thinking limit in tokens, null: none
  transcript: unknown;            // the conversation, or null
  result?: "ok" | "failed"; why?: string | null;  // only detect: a session that failed saves no boxes
}

// Checks the boxes and saves them, replacing the snapshot's earlier run. Wrong boxes:
// nothing saved, a 400 listing what is wrong.
export async function detectSave(ctx: ApiContext, id: SnapshotId, input: DetectSave) {
  await snapshotForDetect(ctx, id);
  const result = input.result ?? "ok";
  const checked = checkReport({ objects: result === "ok" ? input.objects : [] });
  if (!checked.ok) throw new ReadError(`not saved; fix these:\n${checked.errors.join("\n")}`, 400);
  const detections = checked.detections;
  await saveRun(ctx.store, {
    boot: id.boot, sequence: id.sequence, atMs: Date.now(), model: input.by, promptVersion: input.promptVersion, thinking: input.thinking,
    reasoningBudget: input.reasoningBudget, seconds: input.seconds, turns: input.turns, result, why: input.why ?? null,
    transcript: input.transcript === null || input.transcript === undefined ? null : JSON.stringify(input.transcript),
  }, detections);
  ctx.log.note(`detect ${id.sequence} (${input.by}): ${result === "ok" ? `${detections.length} objects` : `failed: ${input.why}`}`);
  const saved = await runOf(ctx.store, id.boot, id.sequence);
  return { snapshot: id.sequence, result, ...(result === "failed" ? { why: input.why } : {}),
           seconds: input.seconds, turns: input.turns, objects: saved!.boxes.map(boxOut) };
}

// detect_save's JSON: {"objects": [...]} and, from a program, by, prompt_version,
// thinking, seconds, turns and transcript (each may be left out: null).
function parseSave(text: string, byFlag: string | undefined): DetectSave {
  let body: Record<string, unknown>;
  try { body = JSON.parse(text); }
  catch (err) { throw new ReadError(`the JSON doesn't parse: ${(err as Error).message}`, 400); }
  if (typeof body !== "object" || body === null || Array.isArray(body)) throw new ReadError('the JSON must be {"objects": [...]}', 400);
  const by = byFlag ?? body.by;
  if (typeof by !== "string" || !by.trim()) throw new ReadError("say who found the objects: --by=<name>", 400);
  const field = <T>(name: string, type: "number" | "boolean"): T | null => {
    const v = body[name];
    if (v === undefined || v === null) return null;
    if (typeof v !== type) throw new ReadError(`${name} must be a ${type}`, 400);
    return v as T;
  };
  return { objects: body.objects, by: by.trim(), promptVersion: field("prompt_version", "number"), thinking: field("thinking", "boolean"),
           reasoningBudget: field("reasoning_budget", "number"), seconds: field("seconds", "number"), turns: field("turns", "number"), transcript: body.transcript ?? null };
}

export const OBJECT_COMMANDS: Record<string, Read> = {
  detect: {
    usage: "detect [n] [--no-thinking] [--reasoning-budget=N]",
    help: "Finds the objects in the camera picture at snapshot n with the vision model and saves its boxes,\n" +
          "replacing what detect found for that snapshot before. Takes ~15 s (the first time also the model loading);\n" +
          "--no-thinking: ~8 s, finds less. --reasoning-budget=N: think at most N tokens (default REASONING_BUDGET in\n" +
          ".env; -1: no limit), then answer. Each box: label, confidence (the model's, 0-100 %), bbox ([ymin, xmin,\n" +
          "ymax, xmax] on 0-1000, y first, whatever order the model gave), floor and distance (cm from the camera to\n" +
          "its front edge). floor: floor (where its bottom edge meets the floor), cut_off (the picture's bottom cuts\n" +
          "it: at most this far), above_horizon or too_far (not placed). Labels: chair, table, sofa, door (the part\n" +
          "that swings), doorway (the opening), plant, shelf, cabinet, box, person, animal, object. result failed:\n" +
          "why says what went wrong. The objects on the map come from all the boxes: robot objects.",
    async run(ctx, args, flags, req) {
      usage(args, this.usage);
      const model = visionModel(ctx);
      const id = await findSnapshot(ctx.store, args[0]);
      const thinking = !flags.has("nothinking"), budgetFlag = req?.query.reasoningbudget;
      if (!thinking && budgetFlag !== undefined) throw new ReadError("--reasoning-budget with --no-thinking: there is no thinking to limit", 400);
      let reasoningBudget: number | null;
      try { reasoningBudget = thinking ? (budgetFlag === undefined ? REASONING_BUDGET : parseBudget(budgetFlag, "--reasoning-budget")) : null; }
      catch (err) { throw new ReadError((err as Error).message, 400); }
      return detectOne(ctx, id, model, { thinking, reasoningBudget });
    },
  },
  detect_all: {
    usage: "detect_all [--from=n]",
    help: "Runs robot detect --no-thinking on every snapshot of the newest boot that detect hasn't run on yet (from\n" +
          "snapshot n on), one at a time; a snapshot without a picture or a pose is left out. One line per snapshot\n" +
          "as it is done (its number, ok or failed, how many objects), then how many ran, failed, and the objects found\n" +
          "in all. About 8 s a snapshot. Ctrl-C stops it after the snapshot it is on.",
    async run(ctx, args, _flags, req) {
      if (args.length) throw new ReadError(`usage: robot ${this.usage}`, 400);
      const model = visionModel(ctx), fromFlag = req?.query.from ?? "0";
      if (!/^\d+$/.test(fromFlag)) throw new ReadError(`--from=${fromFlag}: not a snapshot number`, 400);
      const { boot } = await findSnapshot(ctx.store, undefined);
      const todo = (await ctx.store.read(async c => (await c.runAndReadAll(`SELECT s.sequence FROM snapshots s
        WHERE s.boot_id = $1 AND s.sequence >= $2 AND s.image IS NOT NULL AND s.x IS NOT NULL
          AND NOT EXISTS (SELECT 1 FROM detect_runs r WHERE r.snapshot_id = s.snapshot_id) ORDER BY s.sequence`,
        [boot, Number(fromFlag)])).getRowObjects())).map(r => Number(r.sequence));
      async function* lines() {
        let ran = 0, failed = 0, objects = 0;
        for (const sequence of todo) {
          try {
            const r = await detectOne(ctx, { boot, sequence }, model, { thinking: false, reasoningBudget: null });
            ran++;
            if (r.result === "ok") objects += r.objects.length; else failed++;
            yield { snapshot: sequence, result: r.result, ...(r.result === "ok" ? { objects: r.objects.length } : { why: r.why }) };
          } catch (err) {  // counted, and on to the next (a missing picture file, the model server down)
            ran++; failed++;
            yield { snapshot: sequence, result: "failed", why: (err as Error).message };
          }
        }
        yield { boot, ran, failed, objects };
      }
      return new StreamedAnswer(lines());
    },
  },
  detect_save: {
    usage: "detect_save <n> --by=<name> '<json>'",
    help: "Saves objects found in the camera picture at snapshot n by someone other than robot detect, e.g. an\n" +
          "agent that looked at robot camera n. The JSON: {\"objects\": [{\"label\": \"chair\", \"bbox\": [ymin, xmin, ymax, xmax],\n" +
          "\"confidence\": 85}, ...]}, bbox on a 0-1000 grid, y first; confidence 0-100 %; [] if there is nothing.\n" +
          "Labels as robot detect --help lists them. --by says who found them (saved as the model). The boxes are\n" +
          "saved, replacing what was saved for that snapshot before; the answer is robot detect's. Wrong objects:\n" +
          "nothing is saved and the answer says what to fix.",
    async run(ctx, _args, _flags, req) {
      const m = /^(\S+)\s+([\s\S]+)$/.exec(req?.body ?? "");
      if (!m) throw new ReadError(`usage: robot ${this.usage}`, 400);
      if (!/^\d+$/.test(m[1])) throw new ReadError(`${m[1]} is not a snapshot number`, 400);
      const id = await findSnapshot(ctx.store, m[1]);
      return detectSave(ctx, id, parseSave(m[2], req?.query.by));
    },
  },
  objects: {
    usage: "objects [n] [--transcript]",
    help: "The objects on the map at snapshot n (default: the newest), worked out from the boxes robot detect or\n" +
          "detect_save saved for the boot's snapshots up to n: each box joins the object it fits, or starts a new one.\n" +
          "Each object: id (its number in order), label, x, y (its centre, cm), width, depth (cm), angle (of its front\n" +
          "edge, degrees), how (sure: seen from two places at least 20° apart; else maybe), stands (the places it was\n" +
          "seen from) and snapshots. Then labels (how many objects of each) and several_in_gate (boxes that could have\n" +
          "joined more than one object). Also snapshot n's own run and boxes (see robot detect --help); run null if\n" +
          "detect hasn't run on it. Left out: doors, doorways, persons, animals, and boxes not placed (above_horizon,\n" +
          "too_far). The first " +
          "read of a boot takes up to a minute (its outline map is built). --transcript: snapshot n's whole\n" +
          "conversation with the model instead (its thinking included).",
    async run(ctx, args, flags) {
      usage(args, this.usage);
      const id = await findSnapshot(ctx.store, args[0]);
      if (flags.has("transcript")) {
        const t = await transcriptOf(ctx.store, id.boot, id.sequence);
        if (t === null) throw new ReadError(`detect hasn't run on snapshot ${id.sequence} (robot detect ${id.sequence})`);
        if (t.transcript === null) throw new ReadError(`snapshot ${id.sequence}'s objects were saved by ${t.by} without a conversation`);
        return { snapshot: id.sequence, transcript: JSON.parse(t.transcript) };
      }
      const here = await runOf(ctx.store, id.boot, id.sequence), { objects, severalInGate } = await objectsAt(ctx.store, ctx.outlines, id.boot, id.sequence);
      const labels: Record<string, number> = {};
      for (const o of objects) labels[o.label] = (labels[o.label] ?? 0) + 1;
      return { snapshot: id.sequence, run: here?.run ?? null, boxes: here?.boxes.map(boxOut) ?? [],
               objects: objects.map(objectOut), labels, several_in_gate: severalInGate };
    },
  },
};
