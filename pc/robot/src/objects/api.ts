// robot detect, detect_all, detect_save, objects and objects_ask (doc/OBJECT_PLACING_PLAN.md; before it doc/OBJECTS_PLAN.md): they run at once, as the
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
//   objects_ask [n]             asks the model the open questions about the objects at n (same.ts),
//                               stores the answers (db.ts saveAnswer): one JSON line each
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
import { objectsAt, runOf, saveAnswer, saveRun, transcriptOf, type StoredBox } from "./db.ts";
import type { MapObject, SameQuestion } from "./link.ts";
import { SAME_PROMPT_VERSION, askSame } from "./same.ts";
import { cropOf } from "./crop.ts";
import type { Option } from "./fit.ts";

const cm = (m: number | null) => (m === null ? null : Math.round(m * 100));

// bbox: y first on 0-1000 (labels.ts); distance: cm from the camera to its front edge;
// width: cm, the box's at that distance; size: that width against the label's (place.ts).
const boxOut = (b: StoredBox) => ({ label: b.label, confidence: b.confidence, bbox: b.bbox, floor: b.floor, distance: cm(b.distance), width: cm(b.width), size: b.size });

// How the rectangle was fitted to the ToF's cells (fit.ts): "the camera's", or its move and
// turn ("12 cm nearer, 5 cm left, turned 45°, the box's bottom edge its back").
function fitOut(f: Option): string {
  const parts = [f.along && `${Math.abs(cm(f.along)!)} cm ${f.along < 0 ? "nearer" : "further"}`,
                 f.across && `${Math.abs(cm(f.across)!)} cm ${f.across > 0 ? "left" : "right"}`,
                 f.turn && `turned ${Math.round(f.turn * 180 / Math.PI)}°`, f.back && "the box's bottom edge its back"].filter(Boolean);
  return parts.length ? parts.join(", ") : "the camera's";
}

// An object on the map: its centre, size and the front edge's angle in the map's cm and
// degrees; the snapshots its boxes came from.
const objectOut = (o: MapObject) => ({
  id: o.id, label: o.label, x: cm(o.cx), y: cm(o.cy), width: cm(o.width), depth: cm(o.depth), angle: yawDeg(o.angle),
  how: o.sure ? "sure" : "maybe", stands: o.stands, snapshots: [...new Set(o.sightings.map(s => s.sequence))],
  fit: fitOut(o.fit), cells: `${o.fit.occupied} occupied, ${o.fit.free} free`, ...(o.unconfirmed ? { unconfirmed: true } : {}),
  missed: o.missed, missed_since_seen: o.missedSince, last_seen: o.lastSeen, ...(o.unasked ? { unasked: true } : {}),
});

// Asks the model one "same object?" question (same.ts) with each side's views cropped, and
// stores the answer (db.ts saveAnswer). A failed session stores nothing.
async function askOne(ctx: ApiContext, boot: string, q: SameQuestion, model: string) {
  const crops = (side: SameQuestion["sides"][number]) => Promise.all(side.views.map(async v =>
    cropOf(await readFile(await snapshotForDetect(ctx, { boot, sequence: v.sequence })), v.bbox)));
  const started = Date.now(), pictures: [Buffer[], Buffer[]] = [await crops(q.sides[0]), await crops(q.sides[1])];
  let r;
  try { r = await askSame(ctx.chat!, q, pictures); }
  catch (err) { if (err instanceof ModelError) throw new ReadError(err.message, 502); throw err; }
  const seconds = Math.round((Date.now() - started) / 100) / 10;
  if (r.result === "ok") {
    await saveAnswer(ctx.store, { boot, kind: "same", key: q.key, answer: r.answer, reasons: r.reasons, note: r.note, model,
                                  promptVersion: SAME_PROMPT_VERSION, seconds, transcript: r.transcript, atMs: Date.now() });
  }
  ctx.log.note(`objects_ask ${q.key}: ${r.result === "ok" ? (r.answer.same ? "same" : "not the same") : `failed: ${r.why}`}`);
  return { r, seconds };
}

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

const MAX_ASKED = 100;  // objects_ask: questions a run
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
          "ymax, xmax] on 0-1000, y first, whatever order the model gave), floor, distance (cm from the camera to\n" +
          "its front edge), width (cm, the box's at that distance) and size. floor: floor (where its bottom edge meets\n" +
          "the floor), cut_off (the picture's bottom cuts it: at most this far), above_horizon or too_far (not placed).\n" +
          "size: too_small (under half its label's smallest width), too_big (over twice its largest), ok, or unknown\n" +
          "(not on the floor, or cut at the picture's side: the width is only a bound); only shown, nothing left out.\n" +
          "Labels: chair, table, sofa, door (the part that swings), doorway (the opening), plant, shelf, cabinet, box,\n" +
          "person, animal, object. result failed: why says what went wrong. The objects on the map come from all the\n" +
          "boxes: robot objects.",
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
  objects_ask: {
    usage: "objects_ask [n]",
    help: "Asks the model the open questions about the objects at snapshot n (default: the newest), one at a time,\n" +
          "and stores each answer, so robot objects and the page use it from then on (they never ask). Now one kind:\n" +
          "\"are these the same object?\" for two objects placed within 50 cm (each as one or two zoomed pictures); the\n" +
          "same are joined, and each object takes the label the model saw. After each answer the objects are worked\n" +
          "out again, so a join can open new questions. One line per question (the two sides' labels and snapshots,\n" +
          "same or not, the labels seen, the reasons, the note, seconds), then how many were asked. At most 100\n" +
          "questions a run. Ctrl-C stops it after the question it is on.",
    async run(ctx, args) {
      usage(args, this.usage);
      const model = visionModel(ctx), id = await findSnapshot(ctx.store, args[0]);
      async function* lines() {
        let asked = 0, failed = 0;
        const tried = new Set<string>();
        while (asked < MAX_ASKED) {
          const { questions } = await objectsAt(ctx.store, ctx.outlines, ctx.maps, id.boot, id.sequence);
          const q = questions.find(q => !tried.has(q.key));
          if (!q) break;
          tried.add(q.key);
          asked++;
          const side = (s: SameQuestion["sides"][number]) => `${s.label} (${[...new Set(s.views.map(v => v.sequence))].join(", ")})`;
          try {
            const { r, seconds } = await askOne(ctx, id.boot, q, model);
            if (r.result === "failed") failed++;
            yield { first: side(q.sides[0]), second: side(q.sides[1]), apart: cm(q.apart),
                    ...(r.result === "ok" ? { same: r.answer.same, labels: r.answer.labels, reasons: r.reasons, note: r.note } : { failed: r.why }), seconds };
          } catch (err) {  // the model server failing ends the run; one question's own trouble (a missing picture) doesn't
            failed++;
            yield { first: side(q.sides[0]), second: side(q.sides[1]), failed: (err as Error).message };
            if (err instanceof ReadError && err.status === 502) break;
          }
        }
        yield { snapshot: id.sequence, asked, failed };
      }
      return new StreamedAnswer(lines());
    },
  },
  objects: {
    usage: "objects [n] [--transcript]",
    help: "The objects on the map at snapshot n (default: the newest), worked out from the boxes robot detect or\n" +
          "detect_save saved for the boot's snapshots up to n: each box joins the object it fits, or starts a new one.\n" +
          "Each object: id (its number in order), label, x, y (its centre, cm), width, depth (cm), angle (of its front\n" +
          "edge, degrees), how (sure: seen from two places at least 20° apart; else maybe), stands (the places it was\n" +
          "seen from) and snapshots; fit: how the rectangle was fitted to the ToF's cells (\"the camera's\", or\n" +
          "\"12 cm nearer, 5 cm left, turned 45°\": it moves only to cover more occupied cells), cells (the occupied and\n" +
          "free ones it covers), unconfirmed (mostly free floor to the ToF). missed: the stands (places) whose\n" +
          "camera saw its place after its first box, 0.4-2.5 m away with nothing in between, and detect found nothing\n" +
          "there; missed_since_seen: those after its last sighting, last_seen (a snapshot). Nothing is removed for it.\n" +
          "Then labels (how many objects of each) and several_in_gate (boxes that could have\n" +
          "joined more than one object). Also snapshot n's own run and boxes (see robot detect --help); run null if\n" +
          "detect hasn't run on it. Left out: doors, doorways, persons, animals, boxes not placed (above_horizon,\n" +
          "too_far), and as counted in left_out: far (2.5-5 m away: too rough) and narrow (under 15 cm, a leg, in no\n" +
          "object's place; a narrow box only joins an object, never starts one or changes its place, size or label). The first " +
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
      const here = await runOf(ctx.store, id.boot, id.sequence), { objects, severalInGate, leftOut } = await objectsAt(ctx.store, ctx.outlines, ctx.maps, id.boot, id.sequence);
      const labels: Record<string, number> = {};
      for (const o of objects) labels[o.label] = (labels[o.label] ?? 0) + 1;
      return { snapshot: id.sequence, run: here?.run ?? null, boxes: here?.boxes.map(boxOut) ?? [],
               objects: objects.map(objectOut), labels, several_in_gate: severalInGate, left_out: leftOut };
    },
  },
};
