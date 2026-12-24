// A fake robot for trying the server, the page and the `robot` CLI without the robot:
// connects to the server as PicoA does (ROBOT_PORT on 127.0.0.1) and speaks the wire
// (wire.ts; picoA/app/commands.h, move.h, snapshot.h): hello first, then
//  - replays a stored boot's messages from the database (store.ts replay: moves, tof
//    frames, imu batches, statuses, corrections, snapshots, in the order they came, at their pace or
//    faster), so the page shows that drive as it was;
//  - takes command messages and answers each when it has ended, as a move with its
//    start and end (no frames, no imu batches; a guard, which isn't a move, sees nothing
//    unless a test calls change()), sends its status 4 times a second and
//    its console lines, takes the PC's correction as the robot does (its pose moved,
//    "corrected" before the answer), and for `snap` the boot's next stored
//    snapshot's content, one after another, numbered on from the last one sent and its
//    poses corrected as the robot's would be (restamped), in parts as the robot does. It drives its pose at
//    the robot's speeds (10 cm/s, 29°/s); it knows no map, so it never meets an obstacle.
//   npm run fakerobot -- <boot id> [--speed=<n>] [--no-replay]   (the database: ROBOT_DB, or recordings/robot2.duckdb)
// Point it at a test server with a database of its own (README, "The page without the robot").
import net from "node:net";
import zlib from "node:zlib";
import { fileURLToPath } from "node:url";
import { parseSnapshot } from "./snapshot.ts";
import { packTof, unpackTof } from "./tof_format.ts";
import { ROBOT_PORT } from "./link.ts";
import { corrected, NO_CORRECTION, uncorrected, type Planar } from "./correction.ts";
import { DB_PATH, Store, type Replayed } from "./store.ts";
import { LIMITS } from "./api/firmware.ts";
import {
  HAS, MAP_PARTS, MAP_PART_CELLS, MOVE_KINDS, PART_MAX, TYPE, WIRE_VERSION, WireReader, decode, encodeAnswer, encodeConsole,
  encodeCorrected, encodeHello, encodeMapCleared, encodeMapPart, encodeImuBatch, encodeMoveEnd, encodeMoveStart, encodeSnapshotPart, encodeStatus, encodeTof,
} from "./wire.ts";

const STEP_S = 0.05, SPEED_MPS = 0.1, TURN_RADPS = 0.5, STILL_MS = 200;

export interface FakeSnapshot { bytes: Buffer; sequence: number; pose: { x: number; y: number; yaw: number } | null }

// A stored snapshot as the fake robot sends it again: numbered `sequence`, its pose and its
// ToF frame's corrected by c (as the robot applies its correction); the CRC made again.
export function restamped(bytes: Buffer, sequence: number, c: Planar): Buffer {
  const b = Buffer.from(bytes), length = b.readUInt32LE(5);
  for (let at = 9; at < length - 4;) {
    const type = b[at], n = b.readUInt32LE(at + 1), p = b.subarray(at + 5, at + 5 + n);
    if (type === 1) p.writeUInt32LE(sequence >>> 0, 4);
    if (type === 2) {
      const q = corrected(c, { x: p.readFloatLE(4), y: p.readFloatLE(8), yaw: p.readFloatLE(12) });
      p.writeFloatLE(q.x, 4); p.writeFloatLE(q.y, 8); p.writeFloatLE(q.yaw, 12);
    }
    if (type === 4) {
      const f = corrected(c, unpackTof("compact", Buffer.from(p)));
      packTof("compact", { ...f, yaw: Math.atan2(Math.sin(f.yaw), Math.cos(f.yaw)) }).copy(p);
    }
    at += 5 + n;
  }
  b.writeUInt32LE(zlib.crc32(b.subarray(0, length - 4)) >>> 0, length - 4);
  return b;
}

// The snapshots among a boot's stored messages, as the robot sends them.
export function snapshotsOf(messages: Replayed[]): FakeSnapshot[] {
  return messages.flatMap(m => {
    if (m.type !== "snapshot") return [];
    const s = parseSnapshot(m.bytes);
    return [{ bytes: m.bytes, sequence: s.sequence, pose: s.pose }];
  });
}

export interface FakeRobotOptions {
  port?: number;
  snapshots: FakeSnapshot[];
  replay?: Replayed[];      // a stored boot's messages, sent after hello
  speed?: number;           // the replay this many times faster than it came (Infinity: at once)
  bootId?: string;          // 8 hex digits
  version?: number;         // the wire version it says it speaks (tests: another one)
  echo?: boolean;           // print its console lines
}

export class FakeRobot {
  private socket: net.Socket;
  private opts: Required<FakeRobotOptions>;
  private pose = { x: 0, y: 0, yaw: 0 };
  private correction: Planar = NO_CORRECTION; // the PC's, as the robot keeps it (commands.h, correct)
  private mode = "manual";
  private next = 0;
  private sequence = 0;    // the last snapshot number sent (the replay's too): each new one is the next
  private moves = 0;       // numbered so far (the replay's too)
  private replaying = false;
  private timers: NodeJS.Timeout[] = [];
  // The running action: what it still has to do, step by step; its command's and move's numbers.
  private action: { name: string; kind: string; n: number; move: number; steps: (() => boolean)[]; start: { x: number; y: number; yaw: number }; goal?: number } | null = null;
  private guard: { n: number; timer: NodeJS.Timeout } | null = null; // the running guard
  readonly closed: Promise<void>;
  readonly replayed: Promise<void>; // the replay has all been sent
  private replayDone: () => void = () => {};

  constructor(opts: FakeRobotOptions) {
    this.opts = { port: ROBOT_PORT, bootId: "fa4e0001", version: WIRE_VERSION, echo: false, replay: [], speed: 1, ...opts };
    this.replayed = new Promise(resolve => { this.replayDone = resolve; });
    const first = this.opts.snapshots[0]?.pose;
    if (first) this.pose = { ...first };
    this.socket = net.connect(this.opts.port, "127.0.0.1");
    this.socket.setNoDelay(true);
    this.closed = new Promise(resolve => this.socket.on("close", () => { this.stop(); resolve(); }));
    this.socket.on("error", () => { /* "close" follows */ });
    this.socket.on("connect", () => this.connected());
    const reader = new WireReader();
    this.socket.on("data", (d: Buffer) => {
      for (const raw of reader.push(d)) {
        if (raw.type === TYPE.HEARTBEAT) continue;
        const m = decode(raw);
        if (m.type === "command") this.command(m.n, m.text);
      }
      if (reader.error) { this.say(`Server: sent something that isn't a message (${reader.error}): closing\n`); this.socket.destroy(); }
    });
  }

  stop(): void {
    for (const t of this.timers) clearInterval(t);
    this.timers = [];
    if (this.guard) clearTimeout(this.guard.timer);
    this.socket.destroy();
  }

  private connected(): void {
    this.socket.write(encodeHello({ version: this.opts.version, bootId: this.opts.bootId, build: "fake robot" }));
    this.say("WiFi: connected (fake robot)\nServer: connected\n");
    if (this.opts.replay.length) void this.replay();
    else { this.sendSnapshot(null); this.replayDone(); } // a server connected
    this.timers.push(setInterval(() => {
      if (!this.action) return;
      while (this.action.steps.length && this.action.steps[0]()) this.action.steps.shift();
      if (!this.action.steps.length) this.end("done");
    }, STEP_S * 1000));
    const status = () => {
      if (this.replaying) return; // the replay sends the stored ones
      this.socket.write(encodeStatus({ ...this.pose, mode: this.mode, action: this.action?.kind ?? "", rssi: -55 }));
    };
    status();
    this.timers.push(setInterval(status, 250));
  }

  // The stored messages in their order, each after the gap it came with (divided by speed).
  private async replay(): Promise<void> {
    this.replaying = true;
    const list = this.opts.replay, speed = this.opts.speed;
    this.say(`Replaying boot ${this.opts.bootId}: ${list.length} messages\n`);
    for (let i = 0; i < list.length && !this.socket.destroyed; i++) {
      const gap = i ? (list[i].atMs - list[i - 1].atMs) / speed : 0;
      if (gap > 0 && Number.isFinite(gap)) await new Promise(r => setTimeout(r, Math.min(gap, 10_000)));
      const m = list[i];
      if (m.type === "move_start") { this.moves = Math.max(this.moves, m.start.move); this.socket.write(encodeMoveStart(m.start)); }
      else if (m.type === "move_end") this.socket.write(encodeMoveEnd(m.end));
      else if (m.type === "tof") this.socket.write(encodeTof(m.tof.format, m.tof.move, m.tof.tUs, m.tof.frame));
      else if (m.type === "imu_batch") this.socket.write(encodeImuBatch(m.batch));
      else if (m.type === "status") {
        const p = m.pose;
        this.pose = { x: p.x, y: p.y, yaw: p.yaw };
        this.socket.write(encodeStatus({ x: p.x, y: p.y, yaw: p.yaw, mode: p.mode, action: p.action, rssi: p.rssi ?? 0 }));
      } else if (m.type === "corrected") this.socket.write(encodeCorrected(m.c));
      else { this.sequence = Math.max(this.sequence, parseSnapshot(m.bytes).sequence); this.sendParts(m.bytes); }
    }
    this.replaying = false;
    this.say(`Replay of boot ${this.opts.bootId} done; taking commands\n`);
    this.replayDone();
  }

  private say(text: string): void {
    for (const line of text.split("\n").slice(0, -1)) this.socket.write(encodeConsole(line));
    if (this.opts.echo) process.stdout.write(`robot: ${text}`);
  }

  private answer(n: number, end: string, more: { has?: number; moved?: number; rotated?: number; goal?: number; snapshot?: number } = {},
                 at = this.pose): void {
    this.socket.write(encodeAnswer({ n, end, has: 0, x: at.x, y: at.y, yaw: at.yaw, moved: 0, rotated: 0, goal: 0, snapshot: 0, ...more }));
  }

  private end(how: string): void {
    const a = this.action;
    if (!a) return;
    this.action = null;
    const end = how === "done" ? "ok" : how, moved = Math.hypot(this.pose.x - a.start.x, this.pose.y - a.start.y), rotated = this.pose.yaw - a.start.yaw;
    this.socket.write(encodeMoveEnd({ move: a.move, end, tUs: this.timeUs(), framesSent: 0, framesDropped: 0, moved, rotated,
                                           imuSent: 0, imuDropped: 0 }));
    this.say(`${a.name} ${how}\n`);
    this.answer(a.n, end, { has: HAS.MOVE | (a.goal !== undefined ? HAS.GOAL : 0), moved, rotated, goal: a.goal ?? 0 });
  }

  // µs since power-up, as the robot sends its times.
  private readonly bornMs = Date.now();
  private timeUs(): number { return (Date.now() - this.bornMs) * 1000; }

  private turn(rad: number) {
    let left = Math.abs(rad);
    return () => { const d = Math.min(left, TURN_RADPS * STEP_S); this.pose.yaw += Math.sign(rad) * d; left -= d; return left <= 0; };
  }

  private drive(m: number) {
    let left = Math.abs(m);
    return () => {
      const d = Math.min(left, SPEED_MPS * STEP_S), s = Math.sign(m);
      this.pose.x += s * d * Math.cos(this.pose.yaw); this.pose.y += s * d * Math.sin(this.pose.yaw); left -= d;
      return left <= 0;
    };
  }

  private wait(s: number) { let left = s; return () => (left -= STEP_S) <= 0; }

  // name as the robot prints it; a move: still STILL_MS before and after, as the robot's.
  private begin(name: string, kind: (typeof MOVE_KINDS)[number], n: number, parameter: number, steps: (() => boolean)[], goal?: number): void {
    this.end("replaced");
    if (this.mode === "idle") { this.mode = "manual"; this.say("Mode: manual\n"); }
    const move = ++this.moves;
    this.socket.write(encodeMoveStart({ move, command: n, kind, parameter, tUs: this.timeUs(), preMs: STILL_MS, postMs: STILL_MS, refused: false }));
    this.action = { name, kind, n, move, steps: [this.wait(STILL_MS / 1000), ...steps, this.wait(STILL_MS / 1000)], start: { ...this.pose }, goal };
    this.say(`${name}: started\n`);
  }

  private sendParts(bytes: Buffer): void {
    for (let at = 0; at < bytes.length; at += PART_MAX) this.socket.write(encodeSnapshotPart(bytes.subarray(at, at + PART_MAX)));
  }

  private sendSnapshot(n: number | null): void {
    const snapshots = this.opts.snapshots;
    if (!snapshots.length) { if (n !== null) this.answer(n, "ok", { has: HAS.SNAPSHOT }); return; }
    const s = snapshots[this.next++ % snapshots.length], sequence = ++this.sequence;
    this.sendParts(restamped(s.bytes, sequence, this.correction));
    if (n !== null) this.answer(n, "ok", { has: HAS.SNAPSHOT, snapshot: sequence }, s.pose ? corrected(this.correction, s.pose) : this.pose);
  }

  // Ends the running guard: another command came, or its time is over.
  private endGuard(end: "stopped" | "ok"): void {
    if (!this.guard) return;
    clearTimeout(this.guard.timer);
    this.answer(this.guard.n, end);
    this.guard = null;
  }

  // Something changes in front of the robot (tests): a running guard takes its snapshot.
  change(): void {
    if (!this.guard) return;
    const { n, timer } = this.guard;
    clearTimeout(timer);
    this.guard = null;
    this.say("Movement (camera): 9 blocks, +12 deg (+ = left), +3 deg up\n");
    this.sendSnapshot(n);
  }

  private command(n: number, text: string): void {
    if (/^(drive|rotate|watch|goto|guard|stop$|mode idle)/.test(text)) this.endGuard("stopped");
    const num = (re: RegExp) => re.exec(text)?.slice(1).map(Number) ?? null;
    let v: number[] | null;
    if ((v = num(/^drive (-?\d+)$/))) this.begin("Drive", "drive", n, v[0] / 100, [this.drive(v[0] / 100)]);
    else if ((v = num(/^rotate (-?\d+)$/))) this.begin("Rotate", "rotate", n, v[0] * Math.PI / 180, [this.turn(v[0] * Math.PI / 180)]);
    else if ((v = num(/^watch (\d+)$/))) this.begin("Watch", "watch", n, v[0], [this.wait(v[0])]);
    else if ((v = num(/^goto (-?\d+) (-?\d+)$/))) {
      // As the robot (picoA/app/commands.c): at most LIMITS.gotoCm from where it is.
      if (Math.hypot(v[0] - this.pose.x * 100, v[1] - this.pose.y * 100) > LIMITS.gotoCm) {
        this.say(`Command refused: "${text}": too far from the robot\n`);
        this.answer(n, "out_of_range");
        return;
      }
      const dx = v[0] / 100 - this.pose.x, dy = v[1] / 100 - this.pose.y, d = Math.hypot(dx, dy), bearing = Math.atan2(dy, dx);
      const towards = Math.atan2(Math.sin(bearing - this.pose.yaw), Math.cos(bearing - this.pose.yaw));
      this.begin("Go to", "goto", n, d, [this.turn(towards), this.drive(d)], d);
    } else if ((v = num(/^guard (\d+)(?: tof| camera| light)*$/))) {
      if (v[0] === 0) this.answer(n, "ok");
      else this.guard = { n, timer: setTimeout(() => this.endGuard("ok"), v[0] * 1000) };
    } else if (text === "snap") this.sendSnapshot(n);
    else if (text === "map") {
      const cells = Buffer.alloc(MAP_PART_CELLS);
      for (let part = 0; part < MAP_PARTS; part++) this.socket.write(encodeMapPart({ part, originCx: -30, originCy: -30, cells }));
      this.answer(n, "ok");
    } else if (text === "clear_map") { this.say("Map cleared\n"); this.socket.write(encodeMapCleared()); this.answer(n, "ok"); }
    else if ((v = num(/^correct (-?\d+) (-?\d+) (-?\d+)$/))) {
      if (this.action) { this.say(`Command refused: "${text}": a move runs\n`); this.answer(n, "busy_move"); return; }
      const c = { x: v[0] / 1000, y: v[1] / 1000, yaw: v[2] / 100 * Math.PI / 180 };
      this.pose = corrected(c, uncorrected(this.correction, this.pose));
      this.correction = c;
      this.socket.write(encodeCorrected(c));
      this.answer(n, "ok");
    } else if (/^set (pre|post)_ms \d+$/.test(text)) { this.say(`Set: ${text.slice(4)}\n`); this.answer(n, "ok"); }
    else if (text === "get") { this.say(`pre_ms ${STILL_MS} ms (0-2000)\npost_ms ${STILL_MS} ms (0-2000)\n`); this.answer(n, "ok"); }
    else if (text.startsWith("picob ")) { this.say(`B: fake PicoB: ${text.slice(6)}\n`); this.answer(n, "ok"); }
    else if (/^mode (idle|manual)$/.test(text)) {
      this.mode = text.slice(5);
      if (this.mode === "idle") this.end("stopped");
      this.say(`Mode: ${this.mode}\n`);
      this.answer(n, "ok");
    } else if (text === "stop") { this.end("stopped"); this.mode = "idle"; this.say("Stopped, motors off\nMode: idle\n"); this.answer(n, "ok"); }
    else if (text === "status") { this.say(`fake robot at (${(this.pose.x * 100).toFixed(1)}, ${(this.pose.y * 100).toFixed(1)}) cm\n`); this.answer(n, "ok"); }
    else { this.say(`Command refused: "${text}"\n`); this.answer(n, "refused"); }
  }
}

if (process.argv[1] === fileURLToPath(import.meta.url)) {
  const args = process.argv.slice(2), boot = args.find(a => !a.startsWith("--"));
  const speedArg = args.find(a => a.startsWith("--speed="))?.slice(8);
  if (!boot || !/^[0-9a-f]{8}$/.test(boot) || (speedArg !== undefined && !(Number(speedArg) > 0))) {
    console.error("usage: npm run fakerobot -- <boot id> [--speed=<n>] [--no-replay]   (the database: ROBOT_DB, default recordings/robot2.duckdb)");
    process.exit(2);
  }
  const messages = await new Store(DB_PATH).replay(boot);
  if (!messages.length) { console.error(`no messages of boot ${boot} in ${DB_PATH}`); process.exit(1); }
  const robot = new FakeRobot({ port: Number(process.env.ROBOT_PORT ?? ROBOT_PORT), bootId: boot, snapshots: snapshotsOf(messages),
                                replay: args.includes("--no-replay") ? [] : messages, speed: Number(speedArg ?? 1), echo: true });
  void robot.closed.then(() => { console.log("server closed the connection"); process.exit(0); });
}
