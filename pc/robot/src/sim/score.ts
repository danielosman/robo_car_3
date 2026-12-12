// Scores the PC's pose correction (doc/OUTLINE_MAP_PLAN.md, "Options: more data, then the
// algorithm"): the stored drives with measured truth replayed through the mapper, and the
// simulator's scenarios at several turn drifts; the end error of the corrected pose and of
// odometry. A change to the pose check is kept only if it lowers the corrected error, both
// at the end points and at the camera pairs.
//   npm run score [real|sim]
// Camera pairs: two snapshots of a drive at the same place (odometry within 1 cm) and about the
// same heading (3°) whose pictures match. The pictures' shift is the true turn between them
// (picture_turn.ts), the heading's truth in the middle of a drive. One end point alone swings
// a lot when a few frames change (doc/CHANGELOG.md, 12 Dec, the 6° bend).
// The real drives' frames and sights are read from the store (ROBOT_DB) once, with the
// helper, and kept in recordings/score/<boot>.json (a replay then takes seconds).
import { existsSync, mkdirSync, readFileSync, writeFileSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import { Mapper, type FramePose } from "../maps/outline/mapper.ts";
import { sightsOf, type Sight } from "../maps/outline/sights.ts";
import type { Pose } from "../maps/outline/pose.ts";
import { CellMaps } from "../maps/cell_map.ts";
import { DB_PATH, RECORDINGS_DIRECTORY, Store } from "../store.ts";
import { cameraPicture, readGrayPng } from "../snapshot.ts";
import { BOOTS_FILE, loadBootFolders } from "../boot_folders.ts";
import { pictureTurn } from "./picture_turn.ts";
import { SCENARIOS, run } from "./scenarios.ts";
import { MEASURED_DRIFT } from "./drive.ts";

const DEG = Math.PI / 180;
// The end poses to score against (cm, degrees left; the start pose is 0, 0, 0): at a snapshot's last frame.
// Hand or camera checks, rough (README, "How we work": a hard reading from the sensors beats them where
// there is one); each says where it came from.
const TRUTH = [
  // Daniel's hand measurements of 15 Nov.
  { boot: "0a203718", snapshot: 14, name: "drive 1, after the look round", x: 0, y: 0, yawDeg: 18 },
  { boot: "0a203718", snapshot: 34, name: "drive 1, end", x: 15.5, y: -0.5, yawDeg: 0 },
  { boot: "da005bff", snapshot: 26, name: "drive 2, end of the square", x: 11, y: -14, yawDeg: 20 },
  // 12 Dec, the drift run's end: x and y by Daniel's tape (rough); the heading by the camera (the start
  // and end pictures 15 px apart, about 4.6° at f 188; Daniel: "about 5° to the left"). The ToF can't
  // check it: the start view is a table and chairs, not a flat wall.
  { boot: "5f73eb67", snapshot: 195, name: "drive 3, the drift run's end", x: -7, y: -16, yawDeg: 5 },
];
const SIM = ["square", "things", "door", "loop", "box-stays", "board-stays"], DRIFTS = [1.03, 1.01, 1.003], SEEDS = 3;

const CACHE = path.join(path.dirname(fileURLToPath(import.meta.url)), "../../recordings/score");
const PAIR_M = 0.01, PAIR_RAD = 3 * DEG, PAIR_MATCH = 0.3;  // a camera pair: this close, this little turned, pictures matching this well
type Frame = { frame: { number: number; still: boolean } & Pose; sights: Sight[] };
// A boot as the score replays it: its frames up to its last measured snapshot, each snapshot's
// last frame (its number) and the camera's f (picture pixels).
type Drive = { frames: Frame[]; snapshots: { sequence: number; frame: number }[]; fPx: number };

const err = (p: Pose, t: Pose) => ({ cm: Math.hypot(p.x - t.x, p.y - t.y) * 100, deg: Math.abs(turnOf(p.yaw, t.yaw)) / DEG });
const turnOf = (from: number, to: number) => Math.atan2(Math.sin(to - from), Math.cos(to - from));
const show = (e: { cm: number; deg: number }) => `${e.cm.toFixed(1).padStart(5)} cm ${e.deg.toFixed(1).padStart(5)}°`;

async function driveOf(store: Store | null, boot: string): Promise<Drive> {
  const file = path.join(CACHE, `${boot}.json`);
  if (existsSync(file)) return JSON.parse(readFileSync(file, "utf8"));
  if (!store) throw new Error("no store");
  const stored = await store.snapshotsUpTo(boot, Math.max(...TRUTH.filter(t => t.boot === boot).map(t => t.snapshot)));
  const mounting = await store.mountingOf(boot);
  if (!mounting) throw new Error(`boot ${boot}: not in the store`);
  const maps = new CellMaps(store), zoneRad = mounting.tof.zone_deg * DEG, frames: Frame[] = [], snapshots: Drive["snapshots"] = [];
  let read = 0;
  for (const s of stored) {
    for (const { frame } of await store.framesBetween(boot, read, s.lastFrame))
      frames.push({ frame: { number: frame.number, x: frame.x, y: frame.y, yaw: frame.yaw, still: frame.still },
                    sights: sightsOf(frame, await maps.rays(boot, frame), zoneRad).filter(x => x !== null) });
    read = Math.max(read, s.lastFrame);
    if (frames.length) snapshots.push({ sequence: s.sequence, frame: frames.at(-1)!.frame.number });
  }
  const drive = { frames, snapshots, fPx: mounting.camera.f_px };
  mkdirSync(CACHE, { recursive: true });
  writeFileSync(file, JSON.stringify(drive));
  return drive;
}

// The drive's camera pairs: the turn between the two by the pictures, by odometry, by the correction.
function cameraPairs(boot: string, drive: Drive, poses: readonly FramePose[]): { a: number; b: number; camera: number; odometry: number; corrected: number }[] {
  const folder = loadBootFolders(path.join(RECORDINGS_DIRECTORY, BOOTS_FILE))[boot];
  if (!folder) return [];
  const pose = new Map(poses.map(p => [p.frame, p]));
  const shots = drive.snapshots.flatMap(s => {
    const file = path.join(RECORDINGS_DIRECTORY, cameraPicture(folder, s.sequence)), p = pose.get(s.frame);
    return existsSync(file) && p ? [{ sequence: s.sequence, picture: readGrayPng(readFileSync(file)), p }] : [];
  });
  return shots.flatMap((a, i) => shots.slice(i + 1).flatMap(b => {
    const odometry = turnOf(a.p.odometry.yaw, b.p.odometry.yaw);
    if (Math.hypot(a.p.odometry.x - b.p.odometry.x, a.p.odometry.y - b.p.odometry.y) > PAIR_M || Math.abs(odometry) > PAIR_RAD) return [];
    const seen = pictureTurn(a.picture, b.picture, drive.fPx);
    if (!seen || seen.match < PAIR_MATCH) return [];
    return [{ a: a.sequence, b: b.sequence, camera: seen.rad, odometry, corrected: turnOf(a.p.pose.yaw, b.p.pose.yaw) }];
  }));
}

async function real(): Promise<void> {
  const boots = [...new Set(TRUTH.map(t => t.boot))];
  const store = boots.every(b => existsSync(path.join(CACHE, `${b}.json`))) ? null : new Store(process.env.ROBOT_DB ?? DB_PATH);
  let corrected = 0, odometry = 0, pairsCorrected = 0, pairsOdometry = 0, pairs = 0;
  for (const boot of boots) {
    const drive = await driveOf(store, boot), mapper = new Mapper();
    for (const f of drive.frames) mapper.add(f.frame, f.sights);
    console.log(`boot ${boot}: turn scale learnt ${(mapper.turnScale()! * 100).toFixed(2)} %`);
    for (const t of TRUTH.filter(x => x.boot === boot)) {
      const at = drive.snapshots.find(s => s.sequence === t.snapshot);
      if (!at) throw new Error(`boot ${boot}: no snapshot ${t.snapshot}`);
      const p = mapper.poses().filter(q => q.frame <= at.frame).at(-1)!, truth = { x: t.x / 100, y: t.y / 100, yaw: t.yawDeg * DEG };
      const c = err(p.pose, truth), o = err(p.odometry, truth);
      corrected += c.cm + c.deg; odometry += o.cm + o.deg;
      console.log(`${t.name.padEnd(30)} odometry ${show(o)}   corrected ${show(c)}`);
    }
    const found = cameraPairs(boot, drive, mapper.poses());
    for (const q of found) {
      pairsCorrected += Math.abs(turnOf(q.camera, q.corrected)) / DEG; pairsOdometry += Math.abs(turnOf(q.camera, q.odometry)) / DEG;
      const worst = Math.abs(turnOf(q.camera, q.corrected)) > 2 * DEG ? "   <- corrected off by more than 2°" : "";
      console.log(`  camera pair ${`${q.a}-${q.b}`.padEnd(8)} camera ${(q.camera / DEG).toFixed(1).padStart(5)}°  odometry ${(q.odometry / DEG).toFixed(1).padStart(5)}°  corrected ${(q.corrected / DEG).toFixed(1).padStart(5)}°${worst}`);
    }
    pairs += found.length;
  }
  console.log(`real drives, cm + degrees summed: corrected ${corrected.toFixed(1)}, odometry ${odometry.toFixed(1)}`);
  console.log(`camera pairs (${pairs}), heading off the camera's, degrees summed: corrected ${pairsCorrected.toFixed(1)}, odometry ${pairsOdometry.toFixed(1)}`);
}

function sim(): void {
  for (const scale of DRIFTS) {
    let corrected = 0, odometry = 0;
    const rows: string[] = [];
    for (const name of SIM) {
      let c = { cm: 0, deg: 0 }, o = { cm: 0, deg: 0 };
      for (let seed = 1; seed <= SEEDS; seed++) {
        const s = { ...SCENARIOS.find(x => x.name === name)!, seed, drift: { ...MEASURED_DRIFT, turnScale: scale } }, mapper = new Mapper();
        let truth: Pose = { x: 0, y: 0, yaw: 0 };
        for (const step of run(s)) for (const f of step.frames) { mapper.add(f.frame, f.sights); truth = f.truth; }
        const p = mapper.poses().at(-1)!, ce = err(p.pose, truth), oe = err(p.odometry, truth);
        c = { cm: c.cm + ce.cm / SEEDS, deg: c.deg + ce.deg / SEEDS }; o = { cm: o.cm + oe.cm / SEEDS, deg: o.deg + oe.deg / SEEDS };
      }
      corrected += c.cm + c.deg; odometry += o.cm + o.deg;
      rows.push(`  ${name.padEnd(12)} odometry ${show(o)}   corrected ${show(c)}`);
    }
    console.log(`simulator, turns ${((scale - 1) * 100).toFixed(1)} % off: corrected ${corrected.toFixed(1)}, odometry ${odometry.toFixed(1)}\n${rows.join("\n")}`);
  }
}

const only = process.argv[2];
if (only !== "sim") await real();
if (only !== "real") sim();
process.exit(0);
