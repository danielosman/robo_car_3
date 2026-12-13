// The objects' rows in DuckDB (the tables are in store.ts' SCHEMA): a detection run on a
// snapshot with its boxes, saved replacing that snapshot's earlier run; read back for
// one snapshot. Objects are not stored: objectsAt works them out on every read from the
// boot's boxes (link.ts), so a new pose correction or calibration moves them all.
//   saveRun(store, run, detections)          a run and its boxes, replacing the snapshot's earlier run
//   runOf(store, boot, n)                    the snapshot's run and boxes, each with where it meets the floor
//   objectsAt(store, outlines, maps, boot, n)    the boot's objects from the boxes up to snapshot n (map frame, m and rad),
//                                                solid ones on the cell map's blocked cells then
//   pageObjects(store, outlines, maps, boot, n)  both, for the page
//   transcriptOf(store, boot, n)             the run's conversation
import { timestampValue } from "@duckdb/node-api";
import type { Store } from "../store.ts";
import type { OutlineMaps } from "../maps/outline/index.ts";
import { blockedIn, type CellMaps } from "../maps/cell_map.ts";
import { corrected, rawOf } from "../correction.ts";
import type { Detection, Label } from "./labels.ts";
import { cameraGeometry, place, type CameraGeometry, type Floor, type Size, type SnapshotPoseLike } from "./place.ts";
import { NOTHING_LINKED, objectsOf, type Linked, type Look, type SameAnswer, type Sighting } from "./link.ts";

// model: who found the boxes (the vision model, or detect_save's --by). From detect_save
// the rest may be null: an outside agent doesn't say how it worked.
export interface DetectRun {
  boot: string; sequence: number; atMs: number; model: string; promptVersion: number | null; thinking: boolean | null;
  reasoningBudget: number | null; seconds: number | null; turns: number | null; result: "ok" | "failed"; why: string | null; transcript: string | null;
}

// A stored box, with where its bottom edge meets the floor (place.ts): floor, the
// camera's distance to its front edge and the width it implies (m; null when not placed),
// and that width against its label's (size).
export interface StoredBox extends Detection { n: number; floor: Floor; distance: number | null; width: number | null; size: Size }

const snapshotId = (boot: string, sequence: number) => `${boot}-${sequence}`;
const localUs = (ms: number) => BigInt(Math.round((ms - new Date(ms).getTimezoneOffset() * 60000) * 1000));

// Saves a run, replacing the snapshot's earlier one (to tweak later: keep every run).
export async function saveRun(store: Store, run: DetectRun, detections: Detection[]): Promise<void> {
  const id = snapshotId(run.boot, run.sequence);
  await store.write(async c => {
    await c.run("BEGIN TRANSACTION");
    for (const table of ["detect_runs", "detections"]) await c.run(`DELETE FROM ${table} WHERE snapshot_id = $1`, [id]);
    await c.run(`INSERT INTO detect_runs VALUES ($1, $2, $3, $4, $5, $6, $7, $8, $9, $10, $11, $12, $13)`,
      [id, run.boot, run.sequence, timestampValue(localUs(run.atMs)), run.model, run.promptVersion, run.thinking, run.seconds,
       run.turns, run.result, run.why, run.transcript, run.reasoningBudget]);
    for (const [n, d] of detections.entries()) {
      await c.run("INSERT INTO detections VALUES ($1, $2, $3, $4, $5, $6, $7, $8)", [id, n, d.label, ...d.bbox, d.confidence]);
    }
    await c.run("COMMIT");
  });
}

// One answer of the model about objects (step 3a): a new one for the same key replaces the old.
export interface ObjectAnswer {
  boot: string; kind: "same"; key: string; answer: SameAnswer; reasons: string[]; note: string | null;
  model: string; promptVersion: number; seconds: number; transcript: unknown; atMs: number;
}
export async function saveAnswer(store: Store, a: ObjectAnswer): Promise<void> {
  await store.write(async c => {
    await c.run("BEGIN TRANSACTION");
    await c.run("DELETE FROM object_answers WHERE boot_id = $1 AND kind = $2 AND key = $3", [a.boot, a.kind, a.key]);
    await c.run("INSERT INTO object_answers VALUES ($1, $2, $3, $4, $5, $6, $7, $8, $9, $10, $11)",
      [a.boot, a.kind, a.key, JSON.stringify(a.answer), JSON.stringify(a.reasons), a.note, a.model, a.promptVersion, a.seconds,
       JSON.stringify(a.transcript), timestampValue(localUs(a.atMs))]);
    await c.run("COMMIT");
  });
}

// The boot's "same object?" answers, by key (link.ts World.same).
export async function sameAnswersOf(store: Store, boot: string): Promise<Map<string, SameAnswer>> {
  const rows = await store.read(async c => (await c.runAndReadAll(
    "SELECT key, answer FROM object_answers WHERE boot_id = $1 AND kind = 'same' ORDER BY asked_at, key", [boot])).getRowObjects());
  return new Map(rows.map(r => [String(r.key), JSON.parse(String(r.answer)) as SameAnswer]));
}

// The boot's boxes from snapshots up to `sequence` (only that one: `only`), each with its
// snapshot's pose as raw odometry (the row holds what the robot sent, with its own
// correction: store.ts rawPose), in snapshot order.
async function boxesUpTo(store: Store, boot: string, sequence: number, only = false) {
  const rows = await store.read(async c => (await c.runAndReadAll(`SELECT s.sequence, s.message_number, s.x, s.y, s.yaw, s.pitch,
      d.n, d.label, d.ymin, d.xmin, d.ymax, d.xmax, d.confidence
    FROM detections d JOIN snapshots s ON s.snapshot_id = d.snapshot_id
    WHERE s.boot_id = $1 AND ${only ? "s.sequence = $2" : "s.sequence <= $2"} AND s.x IS NOT NULL ORDER BY s.sequence, d.n`,
    [boot, sequence])).getRowObjects());
  const corrections = await store.corrections(boot);
  return rows.map(r => ({
    sequence: Number(r.sequence), n: Number(r.n), label: String(r.label) as Label, confidence: Number(r.confidence),
    bbox: [Number(r.ymin), Number(r.xmin), Number(r.ymax), Number(r.xmax)] as Detection["bbox"],
    raw: rawOf(corrections, Number(r.message_number), { x: Number(r.x), y: Number(r.y), yaw: Number(r.yaw), pitch: Number(r.pitch ?? 0) }) as SnapshotPoseLike,
  }));
}

// The snapshots up to `sequence` that detect ran on with an ok result (with or without
// boxes: where the camera looked), each with its pose as raw odometry, in snapshot order.
async function looksUpTo(store: Store, boot: string, sequence: number) {
  const rows = await store.read(async c => (await c.runAndReadAll(`SELECT s.sequence, s.message_number, s.x, s.y, s.yaw, s.pitch
    FROM detect_runs r JOIN snapshots s ON s.snapshot_id = r.snapshot_id
    WHERE s.boot_id = $1 AND s.sequence <= $2 AND r.result = 'ok' AND s.x IS NOT NULL ORDER BY s.sequence`, [boot, sequence])).getRowObjects());
  const corrections = await store.corrections(boot);
  return rows.map(r => ({
    sequence: Number(r.sequence),
    raw: rawOf(corrections, Number(r.message_number), { x: Number(r.x), y: Number(r.y), yaw: Number(r.yaw), pitch: Number(r.pitch ?? 0) }) as SnapshotPoseLike,
  }));
}

async function cameraOf(store: Store, boot: string): Promise<CameraGeometry> {
  const mounting = await store.mountingOf(boot);
  if (!mounting) throw new Error(`boot ${boot} has no mounting in the database`);
  return cameraGeometry(mounting);  // the boot's own copy
}

// The snapshot's run and its boxes; null if detect never ran on it.
export async function runOf(store: Store, boot: string, sequence: number) {
  const id = snapshotId(boot, sequence);
  const run = await store.read(async c => (await c.runAndReadAll(`SELECT model, prompt_version, thinking, reasoning_budget, seconds, turns, result, why,
    strftime(ran_at, '%Y-%m-%d %H:%M:%S') AS ran_at FROM detect_runs WHERE snapshot_id = $1`, [id])).getRowObjectsJson()[0]);
  if (!run) return null;
  const rows = await boxesUpTo(store, boot, sequence, true), cam = rows.length ? await cameraOf(store, boot) : null;
  const boxes = rows.map((b): StoredBox => {
    const p = place(b, b.raw, cam!);
    return { n: b.n, label: b.label, confidence: b.confidence, bbox: b.bbox, floor: p.floor, distance: p.distanceM, width: p.width, size: p.size };
  });
  return { run: run as Record<string, unknown>, boxes };
}

// The boot's objects from the boxes of snapshots up to `sequence`: each box's pose is its
// snapshot's raw odometry corrected by the PC's correction then (the outline map's, as it
// lists each snapshot's), so the objects are in the map frame the page draws, and are
// drawn as they are; solid ones sit on the PC's cell map then (its blocked cells, in the
// same frame: link.ts), and each counts its misses from the snapshots detect ran on (the
// same cell map for their lines of sight). The first read of a boot builds its outline map (half a minute for
// a long drive).
const LONG_WALL_M = 1;
export async function objectsAt(store: Store, outlines: Pick<OutlineMaps, "at">, maps: Pick<CellMaps, "viewAtSnapshot">,
                                boot: string, sequence: number): Promise<Linked> {
  const rows = await boxesUpTo(store, boot, sequence);
  if (!rows.length) return NOTHING_LINKED;
  const view = await outlines.at(boot, sequence);
  const correction = new Map((view?.snapshots ?? []).map(s => [s.sequence, s.correction]));
  const poseOf = (n: number, raw: SnapshotPoseLike) => {
    const c = correction.get(n);
    if (!c) throw new Error(`the outline map has no snapshot ${n}`);
    return corrected(c, raw);
  };
  const cam = await cameraOf(store, boot);
  const sightings: Sighting[] = rows.map(b => ({ sequence: b.sequence, n: b.n, label: b.label, confidence: b.confidence, bbox: b.bbox, pose: poseOf(b.sequence, b.raw) }));
  const looks: Look[] = (await looksUpTo(store, boot, sequence)).map(l => ({ sequence: l.sequence, pose: poseOf(l.sequence, l.raw) }));
  const cells = await maps.viewAtSnapshot(boot, sequence);
  // The room's walls: the outline map's walls in the band above L2 (in L1 and L2 a wall is
  // often a piece of furniture's face). A wall's cells are no object's (fit.ts); one 1 m long
  // or more (its edges added up) also offers its direction as a turn.
  const edges = (view?.bands ?? []).filter(b => b.band === "above").flatMap(b => b.loops.flatMap(l => l.edges.filter(e => e.wall)));
  const length = new Map<number, number>();
  for (const e of edges) length.set(e.wall!.number, (length.get(e.wall!.number) ?? 0) + Math.hypot(e.bx - e.ax, e.by - e.ay));
  const walls = edges.map(e => ({ ...e, long: length.get(e.wall!.number)! >= LONG_WALL_M }));
  return objectsOf(sightings, cam, { blocked: blockedIn(cells?.view ?? null), walls, looks, same: await sameAnswersOf(store, boot) });
}

// For the page: the snapshot's run and boxes, and the boot's objects up to it (m and rad,
// as link.ts gives them; robot objects answers in cm and degrees).
export async function pageObjects(store: Store, outlines: Pick<OutlineMaps, "at">, maps: Pick<CellMaps, "viewAtSnapshot">, boot: string, sequence: number) {
  const here = await runOf(store, boot, sequence), { objects, severalInGate } = await objectsAt(store, outlines, maps, boot, sequence);
  return { run: here?.run ?? null, here: here?.boxes ?? [], map: objects, several_in_gate: severalInGate };
}

// The run's conversation (JSON), for looking at what the model said: null if nothing
// ran; transcript null if detect_save saved it without one.
export async function transcriptOf(store: Store, boot: string, sequence: number): Promise<{ by: string; transcript: string | null } | null> {
  const rows = await store.read(async c => (await c.runAndReadAll("SELECT model, transcript FROM detect_runs WHERE snapshot_id = $1",
    [snapshotId(boot, sequence)])).getRowObjects());
  if (!rows.length) return null;
  return { by: String(rows[0].model), transcript: rows[0].transcript === null ? null : String(rows[0].transcript) };
}
