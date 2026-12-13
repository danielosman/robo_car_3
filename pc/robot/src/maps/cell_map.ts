// The PC's cell map (doc/DATA_FLOW_PLAN.md, step 5): the robot's own map code, run in a
// helper program on the Mac (native/cell_map_helper.c), one per boot with that boot's
// mounting. A boot's map is built from its frames in the store, so it is the same
// after a server restart, and "the map at snapshot n" is the map of the frames that
// came before snapshot n. The PC's map is never cleared by the robot's clear_map
// (doc/DATA_FLOW_PLAN.md, decisions).
//   maps.atSnapshot(boot, n, (m, pose) => ...)  the map then and the robot's pose in the
//                                    snapshot, both in the map's frame (corrected, as the page
//                                    draws them and goto points are given; robot check): drive
//                                    (the robot's stop rule, room.h), obstacleWithin, view (its cells)
//   maps.viewAtSnapshot(boot, n)     its cells, kept for the last few maps read (the page's timeline)
//   maps.rays(boot, frame)           each zone's reading placed in the world (tof_rays), by the frame's own pose
//   blockedIn(view)                  its blocked and overhang columns (at a point, or near one) and free ones (objects/ use it)
//   seenIn(view)                     each column's last frames judged free and occupied (objects/)
//   maps.placeBy(placement)          the frames and the snapshot's pose placed by the PC's corrected
//                                    pose (maps/outline), not by the pose they came with; call it before
//                                    the first read. (OutlineMaps is given this class as its Rays and is its
//                                    Placement: two small interfaces, set up in main.ts. If the placement
//                                    fails, so does the read: a map placed partly by odometry would mix frames.)
// The helper is built (cc) once per server run, from the robot's sources as they are.
import { spawn, execFileSync, type ChildProcessWithoutNullStreams } from "node:child_process";
import { mkdirSync, renameSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import type { Store } from "../store.ts";
import type { Pose } from "../link.ts";
import { loadMounting, type Mounting } from "../mounting.ts";
import { packTof, type PosedFrame } from "../tof_format.ts";
import { corrected } from "./outline/mapper.ts";
import { COLUMN, tileColumns } from "../snapshot.ts";

const REPO = fileURLToPath(new URL("../../../../", import.meta.url));
const HELPER = path.join(REPO, "build", "host", "cell_map_helper");
const SOURCES = ["pc/robot/native/cell_map_helper.c", "picoA/app/cell_map.c", "picoA/app/tof_rays.c", "picoA/app/house_map.c",
                 "picoA/app/tof_format.c", "picoA/app/room.c"];
const VIEWS_KEPT = 16; // per boot

export const LAYERS = 3, GRID = 60, TILE_COLS = 20; // picoA/app/cell_map.h, house_map.h
const CELL_M = 0.1;                                  // a cell's side, m
const TILE_BYTES = TILE_COLS * TILE_COLS / 2;
const VERDICTS = ["floor", "obstacle", "unsure"] as const;

// The map's cells as the robot's code holds them (picoA/app/cell_map.h, house_map.h).
export interface CellMapView {
  originX: number; originY: number; cellsX: number; cellsY: number;  // the window, in world cells
  cells: Buffer;                                                      // [layer][ix][iy], one byte a cell
  columns: number[]; confidence: number[];                            // 60 x 60, ix * 60 + iy (picoA/app/cell_map.h)
  tiles: { tx: number; ty: number; columns: Buffer }[];              // the whole-house map outside it, 4 bits a column
  seen: Buffer;                                                       // the helper's 'S' answer (seenIn reads it)
}
// When a column was last judged well (q ≥ 0.3, picoA/app/cell_map.c ERASE_Q) by a frame, as
// the sensor's frame number (picoA/app/tof.c: from 1 at power-up; a snapshot's is
// snapshots.tof_frame_no, not its message number): lastFree, the last that saw L1 free (where
// every object stands: legs, bases); lastOccupied, the last that saw L1 or L2 occupied;
// cleared, whether each layer seen occupied was seen free after that, in the same layer (an
// overhang, L2 occupied over free L1, isn't cleared by L1). null, false: never, since power-up
// (also beyond 12.8 m from the start: native/cell_map_helper.c SEEN_SPAN). The whole house,
// not only the window. Kept by the PC's helper only; the robot keeps no history. Read it once
// per view: it builds a table.
export interface Seen { lastFree: number | null; lastOccupied: number | null; cleared: boolean }
const NEVER: Seen = { lastFree: null, lastOccupied: null, cleared: false };
export function seenIn(view: CellMapView): (x: number, y: number) => Seen {
  const cells = new Map<number, Seen>(), b = view.seen, key = (cx: number, cy: number) => cx * 65536 + cy;
  for (let i = 0, at = 4; i < b.readUInt32LE(0); i++, at += 20) {
    const [free1, occ1, free2, occ2] = [4, 8, 12, 16].map(k => b.readUInt32LE(at + k));
    cells.set(key(b.readInt16LE(at), b.readInt16LE(at + 2)), {
      lastFree: free1 || null, lastOccupied: Math.max(occ1, occ2) || null,
      cleared: (occ1 > 0 || occ2 > 0) && free1 > occ1 && (occ2 === 0 || free2 > occ2),
    });
  }
  return (x, y) => cells.get(key(Math.floor(x / CELL_M), Math.floor(y / CELL_M))) ?? NEVER;
}

// The cell map's columns (snapshot.ts COLUMN) of a view, in the map's frame: at(x, y), whether
// a point's cell is BLOCKED or OVERHANG; free(x, y), whether it is DRIVABLE or OPEN (seen as
// floor with nothing on it); near(x, y, r), the centres of the blocked ones within r of a point
// (on each axis). The window where it reaches, else the whole-house tiles (tile (tx, ty) starts
// at cell (tx × 20 − 10, ty × 20 − 10)). No view: nothing blocked, nothing free.
export interface Blocked {
  at(x: number, y: number): boolean; free(x: number, y: number): boolean; near(x: number, y: number, r: number): [number, number][];
}
export function blockedIn(view: CellMapView | null): Blocked {
  if (!view) return { at: () => false, free: () => false, near: () => [] };
  const tiles = new Map<number, number>(), key = (ix: number, iy: number) => ix * 65536 + iy;
  for (const t of view.tiles) {
    const cols = tileColumns(t), x0 = t.tx * TILE_COLS - TILE_COLS / 2, y0 = t.ty * TILE_COLS - TILE_COLS / 2;
    for (let k = 0; k < cols.length; k++) tiles.set(key(x0 + Math.floor(k / TILE_COLS), y0 + k % TILE_COLS), cols[k]);
  }
  const { originX, originY, cellsX, cellsY, columns } = view;
  const column = (ix: number, iy: number) => {
    const wx = ix - originX, wy = iy - originY;
    return wx >= 0 && wx < cellsX && wy >= 0 && wy < cellsY ? columns[wx * cellsY + wy] : tiles.get(key(ix, iy)) ?? COLUMN.UNKNOWN;
  };
  const blocked = (ix: number, iy: number) => { const c = column(ix, iy); return c === COLUMN.BLOCKED || c === COLUMN.OVERHANG; };
  return {
    at: (x, y) => blocked(Math.floor(x / CELL_M), Math.floor(y / CELL_M)),
    free(x, y) { const c = column(Math.floor(x / CELL_M), Math.floor(y / CELL_M)); return c === COLUMN.DRIVABLE || c === COLUMN.OPEN; },
    near(x, y, r) {
      const out: [number, number][] = [];
      for (let i = Math.floor((x - r) / CELL_M); i <= Math.floor((x + r) / CELL_M); i++)
        for (let j = Math.floor((y - r) / CELL_M); j <= Math.floor((y + r) / CELL_M); j++)
          if (blocked(i, j)) out.push([(i + 0.5) * CELL_M, (j + 0.5) * CELL_M]);
      return out;
    },
  };
}

// A zone's reading in the world (picoA/app/tof_rays.h): where its centre ray ends, the lowest
// and highest ray end, the sensor it was measured from; null: no valid reading, or no pose.
export type ZoneRays = { verdict: (typeof VERDICTS)[number]; point: [number, number, number]; lowM: number; highM: number;
                         origin: [number, number, number] } | null;

// Where a boot's frames are placed up to a snapshot: each frame's pose by its number (none:
// the pose it came with), and the correction then, for the snapshot's own pose (maps/outline).
// Each zone of a frame placed in the world (what OutlineMaps needs of this class).
export interface Rays { rays(boot: string, frame: PosedFrame): Promise<ZoneRays[]> }

export interface Placement {
  placement(boot: string, sequence: number): Promise<{ correction: Pose; poseOf(frame: number): Pose | undefined; path: { x: number; y: number }[] } | null>;
}

// What robot map, robot check and the page read of a map.
export interface CellMap {
  // A drive of distanceM (+ forward) from (x, y) facing yaw, as the robot's rule would end
  // it on this map (picoA/app/room.h): how far it goes, whether an obstacle stops it short.
  // unseenFloor: the stop is floor not seen yet (floor first, picoA/app/room.h), not a thing.
  drive(x: number, y: number, yaw: number, distanceM: number): Promise<{ movedM: number; obstacle: boolean; unseenFloor: boolean }>;
  obstacleWithin(x: number, y: number, r: number): Promise<boolean>; // a blocked or overhang column closer than r
  view(): Promise<CellMapView>;
}

let built = false;
// Builds the helper into a new file and renames it, so tests running at once don't clash.
function buildHelper(): void {
  if (built) return;
  mkdirSync(path.dirname(HELPER), { recursive: true });
  const fresh = `${HELPER}.${process.pid}`;
  execFileSync("cc", ["-std=c11", "-O2", "-Wall", "-Wextra", "-Wdouble-promotion", "-Werror", "-DCELL_MAP_SEEN", "-Icommon", "-IpicoA/app",
                      "-o", fresh, ...SOURCES, "-lm"], { cwd: REPO, stdio: ["ignore", "ignore", "pipe"] });
  renameSync(fresh, HELPER);
  built = true;
}

const f32 = (...v: number[]) => { const b = Buffer.alloc(4 * v.length); v.forEach((x, i) => b.writeFloatLE(x, 4 * i)); return b; };

// One helper process: requests go in order, answers come back in the same order.
class Helper implements CellMap {
  private child: ChildProcessWithoutNullStreams;
  private input = Buffer.alloc(0);
  private waiting: { resolve: (b: Buffer) => void; reject: (e: Error) => void }[] = [];
  private failed: Error | null = null;

  constructor(m: Mounting, note: (text: string) => void) {
    buildHelper();
    const t = m.tof; // the helper takes these five in this order (native/cell_map_helper.c)
    this.child = spawn(HELPER, [t.x_m, t.y_m, t.z_m, t.zone_deg, t.zones_turn_deg].map(String));
    this.child.stdout.on("data", (b: Buffer) => this.take(b));
    this.child.stderr.on("data", (b: Buffer) => { for (const line of b.toString().split("\n")) if (line) note(`cell map: ${line}`); });
    this.child.on("error", err => this.fail(err));
    this.child.stdin.on("error", err => this.fail(err)); // the helper gone mid-write: an error for the callers, not a crash
    this.child.on("exit", code => this.fail(new Error(`the cell map helper stopped (${code})`)));
  }

  get dead(): boolean { return this.failed !== null; }

  private take(b: Buffer): void {
    this.input = Buffer.concat([this.input, b]);
    while (this.input.length >= 4 && this.input.length >= 4 + this.input.readUInt32LE(0)) {
      const n = this.input.readUInt32LE(0), answer = Buffer.from(this.input.subarray(4, 4 + n));
      this.input = this.input.subarray(4 + n);
      this.waiting.shift()?.resolve(answer);
    }
  }

  private fail(err: Error): void {
    this.failed ??= err;
    for (const w of this.waiting.splice(0)) w.reject(this.failed);
  }

  private ask(op: string, payload: Uint8Array = new Uint8Array(0)): Promise<Buffer> {
    if (this.failed) return Promise.reject(this.failed);
    return new Promise((resolve, reject) => {
      this.waiting.push({ resolve, reject });
      this.child.stdin.write(Buffer.concat([Buffer.from(op, "latin1"), Buffer.from(payload)]));
    });
  }

  add(frame: PosedFrame): Promise<Buffer> { return this.ask("F", packTof("compact", frame)); }
  clear(x = 0, y = 0): Promise<Buffer> { return this.ask("C", f32(x, y)); }

  async drive(x: number, y: number, yaw: number, distanceM: number): Promise<{ movedM: number; obstacle: boolean; unseenFloor: boolean }> {
    const b = await this.ask("D", f32(x, y, yaw, distanceM)), moved = b.readFloatLE(0), obstacle = b[4] === 1;
    // Not stopped short: the whole distance itself, not its 32-bit copy.
    return { movedM: obstacle ? moved : Math.abs(distanceM), obstacle, unseenFloor: b[5] === 1 };
  }

  async obstacleWithin(x: number, y: number, r: number): Promise<boolean> {
    return (await this.ask("W", f32(x, y, r)))[0] === 1;
  }

  async view(): Promise<CellMapView> {
    const [b, seen] = await Promise.all([this.ask("V"), this.ask("S")]), cellBytes = LAYERS * GRID * GRID, colBytes = GRID * GRID, tiles: CellMapView["tiles"] = [];
    const tileStart = 8 + cellBytes + 2 * colBytes;
    for (let i = 0, at = tileStart + 2; i < b.readUInt16LE(tileStart); i++, at += 4 + TILE_BYTES)
      tiles.push({ tx: b.readInt16LE(at), ty: b.readInt16LE(at + 2), columns: Buffer.from(b.subarray(at + 4, at + 4 + TILE_BYTES)) });
    return { originX: b.readInt32LE(0), originY: b.readInt32LE(4), cellsX: GRID, cellsY: GRID,
             cells: Buffer.from(b.subarray(8, 8 + cellBytes)),
             columns: [...b.subarray(8 + cellBytes, 8 + cellBytes + colBytes)],
             confidence: [...b.subarray(8 + cellBytes + colBytes, tileStart)], tiles, seen };
  }

  async columnsOf(cells: Uint8Array): Promise<{ columns: number[]; confidence: number[] }> {
    const b = await this.ask("K", cells), colBytes = GRID * GRID;
    return { columns: [...b.subarray(0, colBytes)], confidence: [...b.subarray(colBytes, 2 * colBytes)] };
  }

  async rays(frame: PosedFrame): Promise<ZoneRays[]> {
    const b = await this.ask("R", packTof("compact", frame)), out: ZoneRays[] = [];
    for (let i = 0, at = 0; i < 64; i++, at += 33) {
      const v = b[at], f = (k: number) => b.readFloatLE(at + 1 + 4 * k);
      out.push(v === 255 ? null : { verdict: VERDICTS[v], point: [f(0), f(1), f(2)], lowM: f(3), highM: f(4), origin: [f(5), f(6), f(7)] });
    }
    return out;
  }

  close(): void {
    this.fail(new Error("the cell map helper was closed"));
    this.child.stdin.end();
  }
}

// A boot's helper: fedUpTo, the message number of the last frame it has been given.
interface BootMap { helper: Helper; fedUpTo: number; chain: Promise<unknown>; views: Map<number, CellMapView> }

// Each boot's map, built from the store when it is read. Keeps the last few boots' helpers.
export class CellMaps implements Rays {
  private store: Store;
  private note: (text: string) => void;
  private keep: number;
  private boots = new Map<string, Promise<BootMap>>();
  private plain: Helper | null = null;
  private placement: Placement | null = null;

  constructor(store: Store, note: (text: string) => void = () => {}, keep = 2) {
    this.store = store;
    this.note = note;
    this.keep = keep;
  }

  placeBy(placement: Placement): void { this.placement = placement; }

  // Runs fn alone on the boot's map at snapshot `sequence` and the robot's pose in it; null
  // if there is no such snapshot.
  async atSnapshot<T>(boot: string, sequence: number, fn: (m: CellMap, pose: Pose | null) => Promise<T>): Promise<T | null> {
    const s = await this.placed(boot, sequence);
    return s && this.upTo(boot, s.lastFrame, s.poseOf, m => fn(m, s.pose));
  }

  // The map's cells at snapshot `sequence` and the pose in it (as atSnapshot); a map read
  // before is kept (a past map never changes), so moving along the page's timeline is quick.
  // path: each frame's corrected pose since power-up; null without a placement.
  async viewAtSnapshot(boot: string, sequence: number): Promise<{ view: CellMapView; pose: Pose | null; path: { x: number; y: number }[] | null } | null> {
    const s = await this.placed(boot, sequence);
    if (!s) return null;
    const b = await this.boot(boot), kept = b.views.get(s.lastFrame);
    const view = kept ?? await this.upTo(boot, s.lastFrame, s.poseOf, m => m.view());
    b.views.delete(s.lastFrame);
    b.views.set(s.lastFrame, view);
    for (const old of b.views.keys()) if (b.views.size > VIEWS_KEPT) b.views.delete(old);
    return { view, pose: s.pose, path: s.path };
  }

  // A snapshot's last frame, its pose and each frame's pose: corrected if placed by a placement (then also the path).
  private async placed(boot: string, sequence: number) {
    const s = await this.store.snapshotFrames(boot, sequence);
    if (!s) return null;
    const p = this.placement && await this.placement.placement(boot, sequence).catch((err: Error) => {
      throw new Error(`the cell map is placed by the outline map, which failed: ${err.message}`);
    });
    const correction = p?.correction ?? { x: 0, y: 0, yaw: 0 };
    return { lastFrame: s.lastFrame, pose: s.pose && corrected(correction, s.pose), poseOf: p?.poseOf ?? (() => undefined), path: p?.path ?? null };
  }

  // Each zone of a frame of the boot, placed in the world with the boot's mounting.
  async rays(boot: string, frame: PosedFrame): Promise<ZoneRays[]> {
    return (await this.boot(boot)).helper.rays(frame);
  }

  // Each column's class and confidence for a 3 x 60 x 60 window of cells (cell_map_column_of).
  async columnsOf(cells: Buffer): Promise<{ columns: number[]; confidence: number[] }> {
    const any = await [...this.boots.values()][0]?.catch(() => null);
    if (any && !any.helper.dead) return any.helper.columnsOf(cells);
    if (!this.plain || this.plain.dead) this.plain = new Helper(loadMounting(), this.note);
    return this.plain.columnsOf(cells);
  }

  close(): void {
    this.plain?.close();
    this.plain = null;
    for (const b of this.boots.values()) void b.then(m => m.helper.close(), () => {});
    this.boots.clear();
  }

  // Runs fn alone on the map of the boot's frames up to message lastFrame, each placed by
  // poseOf (undefined: its own pose): the frames since the last read are added; going back,
  // the map starts again from the first frame. (A frame's corrected pose never changes later.)
  private async upTo<T>(boot: string, lastFrame: number, poseOf: (frame: number) => Pose | undefined, fn: (m: CellMap) => Promise<T>): Promise<T> {
    const b = await this.boot(boot);
    const run = b.chain.then(async () => {
      if (b.fedUpTo > lastFrame) { await b.helper.clear(); b.fedUpTo = 0; }
      const frames = await this.store.framesBetween(boot, b.fedUpTo, lastFrame);
      await Promise.all(frames.map(({ frame }) => b.helper.add({ ...frame, ...poseOf(frame.number) })));
      b.fedUpTo = lastFrame;
      return fn(b.helper);
    });
    b.chain = run.catch(() => {});
    return run;
  }

  // The boot's helper (started with its mounting), the newest used last; a dead one is started again.
  private async boot(boot: string): Promise<BootMap> {
    let b = this.boots.get(boot);
    if (b && (await b.catch(() => null))?.helper.dead !== false) b = undefined;
    this.boots.delete(boot);
    b ??= this.store.mountingOf(boot).then(m => {
      if (!m) throw new Error(`no boot ${boot} in the database`);
      return { helper: new Helper(m, this.note), fedUpTo: 0, chain: Promise.resolve(), views: new Map() };
    });
    this.boots.set(boot, b);
    for (const [old, p] of this.boots) {
      if (this.boots.size <= this.keep) break;
      this.boots.delete(old);
      void p.then(m => m.chain.then(() => m.helper.close()), () => {});
    }
    return b;
  }
}
