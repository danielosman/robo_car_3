// The commands that go into the queue (doc/CLI_API_PLAN.md): the moves, given to
// `robot steer` ("d50 r30 g120,40 w60"), and the other actions, each its own
// command (snap, guard <s> [tof] [camera] [light], stop, clear_map, mode idle|manual, report,
// get, set <name> <value>, picob <text>). A command is a name and its values: numbers, or a word's index (mode
// idle/manual = 0/1); set and picob carry text instead, which the robot checks (set:
// PicoA's settings; picob: passed on to PicoB; doc/COMMUNICATION_PLAN.md). Written in
// answers as typed ("steer d50", "mode idle", "set pre_ms 300"), and to the robot long
// and numbered ("drive 50 #17"). Each move is one move on the robot (picoA/app/move.h):
// "steer r30 d50" is two, each standing still before and after.
//
// steer's grammar: moves one after another, spaces optional; each a letter (d, r, g,
// w) or its long name, then whole numbers (a minus allowed), goto's two separated by
// a comma or spaces. "r30d50", "g120,40 w60", "rotate 30 drive 50".
import { LIMITS, SPEED } from "./firmware.ts";

export type MoveName = "drive" | "rotate" | "goto" | "watch";
export type CommandName = MoveName | "snap" | "guard" | "stop" | "clear_map" | "mode" | "report" | "get" | "set" | "picob";
// auto: a snap the API added after a move (auto_snap). text: set's, picob's and guard's
// (whose seconds are also its value).
export interface Command { name: CommandName; values: number[]; text?: string; auto?: boolean }

interface Range { min: number; max: number; unit: string }
export interface MoveSpec { name: MoveName; letter: string; values: Range[]; does: string }

const range = (unit: string, max: number, min = -max): Range => ({ min, max, unit });

export const MOVES: readonly MoveSpec[] = [
  { name: "drive", letter: "d", values: [range("cm", LIMITS.driveCm)],
    does: "Drive straight. Negative drives backwards. Stops before an obstacle on the map." },
  { name: "rotate", letter: "r", values: [range("degrees", LIMITS.rotateDeg)],
    does: "Turn on the spot. Positive turns left, negative right." },
  { name: "goto", letter: "g", values: [range("cm", LIMITS.pointCm), range("cm", LIMITS.pointCm)],
    does: `Go to a point on the map: turn towards it, then drive there. At most ${LIMITS.gotoCm} cm from the robot ` +
          "(farther: refused); stops before obstacles." },
  { name: "watch", letter: "w", values: [range("s", LIMITS.watchMaxS, LIMITS.watchMinS)],
    does: "For that many seconds, turn towards anything that moves." },
];
// The other actions: their words, if they take one; "text" for set, picob and guard.
export const ACTIONS: Record<Exclude<CommandName, MoveName>, readonly string[] | "text" | null> = {
  snap: null, guard: "text", stop: null, clear_map: null, mode: ["idle", "manual"], report: null, get: null, set: "text", picob: "text",
};
// The commands whose answer is the robot's lines (the printout).
export const PRINTS: ReadonlySet<CommandName> = new Set<CommandName>(["guard", "report", "get", "set", "picob"]);
// Ends the robot's running guard, if there is one, and does nothing else (picoA/app/commands.h).
export const END_GUARD: Command = { name: "guard", values: [0], text: "0" };
// A command's text to the robot is at most 46 characters (picoA/app/wire.h).
const ROBOT_TEXT_MAX = 46;
// The robot's word where it isn't the command's name: report asks it for its status printout.
const ROBOT_WORD: Partial<Record<CommandName, string>> = { report: "status" };

const MOVE = new Map(MOVES.map(m => [m.name, m]));
const isMoveName = (n: CommandName): n is MoveName => MOVE.has(n as MoveName);
// Every way to name a move, longest first: the scanner takes the first that matches.
const NAMES = MOVES.flatMap(m => [[m.name, m] as const, [m.letter, m] as const]).sort((a, b) => b[0].length - a[0].length);

export type Parsed = { commands: Command[] } | { error: string };

// The moves of `robot steer`.
export function parseSteer(text: string): Parsed {
  const commands: Command[] = [];
  let at = 0;
  const space = () => { while (at < text.length && /\s/.test(text[at])) at++; };
  for (space(); at < text.length; space()) {
    const found = NAMES.find(([name]) => text.startsWith(name, at));
    if (!found) return { error: `${text.slice(at).split(/\s/)[0]} is not a move (robot steer --help)` };
    const [written, m] = found;
    const start = at;
    at += written.length;
    const values: number[] = [];
    for (const k of m.values.keys()) {
      const sep = (k > 0 ? /^\s*,\s*|^\s+/ : /^\s*/).exec(text.slice(at));
      if (sep) at += sep[0].length;
      const n = /^-?\d+/.exec(text.slice(at));
      if (!n) return { error: `${written} needs ${m.values.length > 1 ? `${m.values.length} numbers` : "a number"}` };
      at += n[0].length;
      values.push(Number(n[0]));
    }
    const out = m.values.findIndex((v, i) => values[i] < v.min || values[i] > v.max);
    if (out >= 0) return { error: `${text.slice(start, at)}: ${m.letter} takes ${m.values[out].min} to ${m.values[out].max}` };
    commands.push({ name: m.name, values });
  }
  if (!commands.length) return { error: "no moves (robot steer --help)" };
  return { commands };
}

// One of the other actions with its argument ("idle", or 0/1; config "pre_ms 300");
// null if name isn't one.
export function parseAction(name: string, arg: string): Parsed | null {
  if (!Object.hasOwn(ACTIONS, name)) return null;
  const n = name as keyof typeof ACTIONS, words = ACTIONS[n], a = arg.trim().replace(/\s+/g, " ");
  if (!words) return a ? { error: `${name} takes nothing` } : { commands: [{ name: n, values: [] }] };
  if (n === "guard") {
    const m = /^(\d+)((?: (?:tof|camera|light))*)$/.exec(a);
    if (!m) return { error: "guard takes seconds, then any of tof, camera, light (robot guard --help)" };
    const seconds = Number(m[1]), sensors = [...new Set(m[2].split(" ").filter(Boolean))];
    if (seconds < 1 || seconds > LIMITS.guardMaxS) return { error: `guard ${a}: guard takes 1 to ${LIMITS.guardMaxS} s` };
    return { commands: [{ name: n, values: [seconds], text: [seconds, ...sensors].join(" ") }] };
  }
  if (words === "text") {
    if (n === "set" && !/^\w+ -?\d+(\.\d+)?$/.test(a)) return { error: "set takes a name and a number (robot get lists them)" };
    if (!a) return { error: "picob takes PicoB's command (robot picob --help)" };
    if (!/^[\x20-\x7e]+$/.test(a) || `${n} ${a}`.length > ROBOT_TEXT_MAX)
      return { error: `${name} takes printable text, at most ${ROBOT_TEXT_MAX - n.length - 1} characters` };
    return { commands: [{ name: n, values: [], text: a }] };
  }
  const index = /^[01]$/.test(a) ? Number(a) : words.indexOf(a);
  return index < 0 ? { error: `${name} takes ${words.join(" or ")}` } : { commands: [{ name: n, values: [index] }] };
}

// As typed: "steer d50", "steer g120,40", "snap", "mode idle", "set pre_ms 300".
export function commandText(c: Command): string {
  if (isMoveName(c.name)) return `steer ${MOVE.get(c.name)!.letter}${c.values.join(",")}`;
  if (c.text !== undefined) return `${c.name} ${c.text}`;
  const words = ACTIONS[c.name];
  return Array.isArray(words) ? [c.name, words[c.values[0]], ...c.values.slice(1).map(String)].join(" ") : c.name;
}

// To the robot, in a command message with its number: "drive 50", "goto 120 40",
// "mode idle", "set pre_ms 300", "picob report", "snap". The robot's words are the
// command names (picoA/app/commands.h), but for report (ROBOT_WORD).
export function robotText(c: Command): string {
  if (c.text !== undefined) return `${c.name} ${c.text}`;
  const words = isMoveName(c.name) ? null : ACTIONS[c.name];
  const values = Array.isArray(words) ? [words[c.values[0]], ...c.values.slice(1).map(String)] : c.values.map(String);
  return [ROBOT_WORD[c.name] ?? c.name, ...values].join(" ");
}

export const isMove = (c: Command) => isMoveName(c.name);

// The commands with a snap after each move, when autoSnap is on.
export function withSnaps(commands: Command[], autoSnap: boolean): Command[] {
  return autoSnap ? commands.flatMap(c => (isMove(c) ? [c, { name: "snap" as const, values: [], auto: true }] : [c])) : commands;
}

// How long the robot may take to answer: what the command should take, twice, plus
// 10 s (starting, standing still before and after: at most 2 s each, the link). A guard
// ends on time: its seconds, plus 20 s for its snapshot.
export function timeLimitMs(c: Command): number {
  if (c.name === "guard") return (c.values[0] + 20) * 1000;
  const turnS = (deg: number) => (Math.abs(deg) * Math.PI / 180) / SPEED.turnRadps;
  const driveS = (cm: number) => Math.abs(cm) / 100 / SPEED.driveMps;
  const expectedS = c.name === "drive" ? driveS(c.values[0])
    : c.name === "rotate" ? turnS(c.values[0])
    : c.name === "goto" ? turnS(180) + driveS(LIMITS.gotoCm)
    : c.name === "watch" ? c.values[0]
    : 0;
  return Math.round((2 * expectedS + 10) * 1000);
}
