// Tests for queue.ts, runner.ts and answers.ts: commands one at a time in the order
// they came, whoever sent them; anything not ok empties the queue ("dropped"), after a
// move's own snap; stop skips it; every answer to its sender and to everyone. The
// runner: numbered lines to the robot, answers matched by number, not connected,
// no answer, a snap answered once its snapshot is stored. The answers' fields.
import { test } from "node:test";
import assert from "node:assert/strict";
import { EventEmitter } from "node:events";
import { parseAction, parseSteer, withSnaps, type Command } from "./commands.ts";
import type { Answer, Outcome, Sender } from "./answers.ts";
import { CommandQueue } from "./queue.ts";
import { CommandRunner, StoredSnapshots, type Runner } from "./runner.ts";
import type { DoneRecord } from "../link.ts";

const steer = (text: string) => withSnaps((parseSteer(text) as { commands: Command[] }).commands, true);
const action = (name: string, arg = "") => (parseAction(name, arg) as { commands: Command[] }).commands;
const short = (a: Answer) => `${a.command} ${a.result}${a.why ? ` (${a.why})` : ""}`;

// A runner the test ends by hand: each run waits until finish() is called.
class FakeRunner implements Runner {
  started: string[] = [];
  private pending: ((o: Outcome) => void)[] = [];
  run(c: Command): Promise<Outcome> {
    this.started.push(c.name);
    return new Promise(resolve => this.pending.push(resolve));
  }
  // The oldest one still running, or the at-th.
  finish(o: Outcome = { result: "ok" }, at = 0): void { this.pending.splice(at, 1)[0](o); }
}
const tick = () => new Promise(r => setImmediate(r));

test("one at a time, in order, whoever sent them; not ok drops the rest, after the move's snap", async () => {
  const runner = new FakeRunner(), everyone: string[] = [], cli: string[] = [], page: string[] = [];
  const q = new CommandQueue(runner, (a: Answer, s: Sender) => everyone.push(`${s} ${short(a)}`));
  const first = q.submit(steer("r30"), "cli", a => cli.push(short(a)));
  const second = q.submit(steer("d50 d50"), "page", a => page.push(short(a)));
  await tick();
  assert.deepEqual(runner.started, ["rotate"]); // the page's wait their turn
  assert.deepEqual(q.state(), { running: "steer r30", waiting: ["snap", "steer d50", "snap", "steer d50", "snap"] });
  runner.finish(); await tick();
  runner.finish({ result: "ok", snapshot: 4 }); await first;
  assert.deepEqual(cli, ["steer r30 ok", "snap ok"]);
  await tick();
  runner.finish({ result: "obstacle", moved: 31, rotated: 0 });
  await tick();
  assert.equal(runner.started.at(-1), "snap"); // where it ended up
  runner.finish({ result: "ok", snapshot: 5 });
  await second;
  assert.deepEqual(page, ["steer d50 obstacle", "snap ok", "steer d50 dropped (steer d50 ended: obstacle)", "snap dropped (steer d50 ended: obstacle)"]);
  assert.equal(everyone.length, cli.length + page.length);
  assert.ok(everyone.includes("page snap ok"));
  assert.deepEqual(q.state(), { running: null, waiting: [] });
});

test("a failure drops everything still waiting", async () => {
  const runner = new FakeRunner(), answers: string[] = [];
  const q = new CommandQueue(runner, () => {});
  const asked = q.submit([...action("clear_map"), ...action("snap")], "cli", a => answers.push(short(a)));
  await tick();
  runner.finish({ result: "failed", why: "robot not connected" });
  await asked;
  assert.deepEqual(answers, ["clear_map failed (robot not connected)", "snap dropped (clear_map ended: failed)"]);
});

test("stop skips the queue and empties it", async () => {
  const runner = new FakeRunner(), answers: string[] = [];
  const q = new CommandQueue(runner, () => {});
  const moves = q.submit(steer("d100 r90"), "page", a => answers.push(short(a)));
  await tick();
  const stopped = q.stop("cli", a => answers.push(short(a)));
  assert.deepEqual(runner.started, ["drive", "stop"]); // at once, past the running drive
  assert.deepEqual(answers, ["snap dropped (stop)", "steer r90 dropped (stop)", "snap dropped (stop)"]);
  runner.finish({ result: "stopped" }); // the drive
  runner.finish(); // the stop
  await Promise.all([moves, stopped]);
  assert.deepEqual(answers.slice(3).sort(), ["steer d100 stopped", "stop ok"]);
});

test("a guard gives way: a new command ends it and runs; one the robot lost is given up", async () => {
  const runner = new FakeRunner(), answers: string[] = [];
  const q = new CommandQueue(runner, () => {}, 20);
  const say = (a: Answer) => { answers.push(short(a)); };
  const ran = () => runner.started.splice(0);
  // Another command: the guard is ended once, and what came isn't dropped.
  void q.submit(action("guard", "600"), "cli", say);
  await tick();
  assert.deepEqual(ran(), ["guard"]);
  const moves = q.submit(steer("d50"), "page", say);
  void q.submit(action("get"), "page", say);
  assert.deepEqual(ran(), ["guard"]); // guard 0
  runner.finish({ result: "stopped" }); runner.finish(); // the guard, guard 0
  await tick();
  assert.deepEqual(ran(), ["drive"]);
  runner.finish(); await tick(); runner.finish(); await moves; await tick(); runner.finish(); await tick();
  assert.deepEqual(answers.splice(0), ["guard 600 stopped", "steer d50 ok", "snap ok", "get ok"]);
  ran();
  // Stop ends it too, itself; a command already waiting behind a guard ends it at its start.
  void q.submit(action("guard", "600"), "cli", say);
  await tick();
  const stopped = q.stop("cli", say);
  assert.deepEqual(ran(), ["guard", "stop"]);
  runner.finish({ result: "stopped" }); runner.finish();
  await stopped; await tick();
  assert.deepEqual(answers.splice(0).sort(), ["guard 600 stopped", "stop ok"]);
  void q.submit([...action("guard", "5"), ...action("get")], "cli", say);
  await tick();
  assert.deepEqual(ran(), ["guard", "guard"]);
  runner.finish({ result: "ok", snapshot: 7 }); runner.finish(); await tick(); // it woke just then
  runner.finish(); await tick();
  assert.deepEqual(answers.splice(0), ["guard 5 ok", "get ok"]);
  // The robot restarted: told at once. A guard that doesn't answer its end: given up.
  void q.submit(action("guard", "600"), "cli", say);
  await tick();
  q.robotRestarted();
  await tick();
  assert.deepEqual(answers.splice(0), ["guard 600 failed (the robot restarted)"]);
  runner.finish();
  const lost = q.submit(action("guard", "600"), "cli", say);
  await tick();
  const after = q.submit(action("snap"), "cli", say);
  runner.finish({ result: "ok" }, 1); // guard 0 is answered, the guard itself never
  await Promise.all([lost, after]);
  assert.deepEqual(answers.splice(0), ["guard 600 failed (no answer)", "snap dropped (guard 600 ended: failed)"]);
});

// The robot as the runner sees it: the lines sent; answers sent back by hand.
class FakeRobot extends EventEmitter {
  connected = true;
  lines: string[] = [];
  sendCommand(n: number, text: string): boolean { if (this.connected) this.lines.push(`${text} #${n}`); return this.connected; }
  done(d: Partial<DoneRecord> & { end: string }): void {
    const n = Number(/#(\d+)$/.exec(this.lines.at(-1)!)![1]);
    this.emit("done", { n, pose: { x: 0.43, y: -0.04, yaw: Math.PI / 6 }, movedM: null, rotatedDeg: null, goalM: null, snapshot: null, ...d });
  }
}

test("the runner: numbered lines, answers by number, not connected, no answer, a stored snap", async () => {
  const robot = new FakeRobot(), stored = new StoredSnapshots();
  const runner = new CommandRunner(robot, stored, c => (c.name === "watch" ? 30 : 1000));
  const [drive, watch] = (parseSteer("d50 w5") as { commands: Command[] }).commands;
  const driving = runner.run(drive);
  assert.deepEqual(robot.lines, ["drive 50 #1"]);
  robot.emit("done", { n: 7, end: "ok" }); // nothing waits for 7: ignored
  robot.done({ end: "obstacle", movedM: 0.31, rotatedDeg: 0 });
  assert.deepEqual(await driving, { result: "obstacle", pose: { x: 43, y: -4, yaw: 30 }, moved: 31, rotated: 0 });
  assert.deepEqual(await runner.run(watch), { result: "failed", why: "no answer" });
  const snapping = runner.run(action("snap")[0]);
  robot.done({ end: "ok", snapshot: 41 });
  let settled = false;
  void snapping.then(() => { settled = true; });
  await tick();
  assert.ok(!settled); // not stored yet
  stored.add("1a2b3c4d", 41);
  assert.deepEqual(await snapping, { result: "ok", pose: { x: 43, y: -4, yaw: 30 }, snapshot: 41 });
  assert.equal(stored.newest(), 41);
  robot.connected = false;
  assert.deepEqual(await runner.run(drive), { result: "failed", why: "robot not connected" });
});

test("a snapshot cut on its way: said 10 s after the answer, not at a long guard's end; numbers start where told", async t => {
  t.mock.timers.enable({ apis: ["setTimeout"] });
  const robot = new FakeRobot(), runner = new CommandRunner(robot, new StoredSnapshots(), undefined, 5000);
  const guarding = runner.run(action("guard", "3600")[0]);
  assert.deepEqual(robot.lines, ["guard 3600 #5000"]);
  robot.done({ end: "ok", snapshot: 41 });
  for (let i = 0; i < 5; i++) await Promise.resolve();
  t.mock.timers.tick(10_000);
  assert.deepEqual(await guarding, { result: "failed", why: "no answer (the snapshot wasn't stored)" });
});

test("answers: safety stops, refused with the reason, an action without a pose", async () => {
  const robot = new FakeRobot(), runner = new CommandRunner(robot, new StoredSnapshots());
  const run = async (c: Command, d: Partial<DoneRecord> & { end: string }) => {
    const going = runner.run(c);
    robot.done(d);
    return going;
  };
  const move = (text: string) => (parseSteer(text) as { commands: Command[] }).commands[0];
  assert.deepEqual(await run(move("g300,0"), { end: "ok", goalM: 2.57, movedM: 2.57, rotatedDeg: 5 }),
                   { result: "ok", pose: { x: 43, y: -4, yaw: 30 }, moved: 257, rotated: 5 });
  assert.deepEqual(await run(move("r30"), { end: "tilt", movedM: 0, rotatedDeg: 12 }),
                   { result: "safety_stop", why: "tilt", pose: { x: 43, y: -4, yaw: 30 }, moved: 0, rotated: 12 });
  assert.equal((await run(move("d30"), { end: "wheels" })).why, "wheels");
  assert.deepEqual(await run(action("set", "pre_ms 300")[0], { end: "ok" }), { result: "ok" });
  // set's and picob's rules are the robot's: its lines (the printout) say why.
  assert.equal((await run(action("set", "pre_ms 3000")[0], { end: "out_of_range" })).why, 'refused by the robot: "set pre_ms 3000" (printout says why)');
  assert.equal((await run(action("picob", "fly")[0], { end: "refused" })).why, 'refused by the robot: "picob fly" (printout says why)');
  assert.equal((await run(action("picob", "report")[0], { end: "picob_lost" })).why, "PicoB lost");
  // Each refusal says why: the rule, the value, the limit (the robot at 43, -4 cm).
  assert.deepEqual(await run(move("d30"), { end: "refused" }),
                   { result: "failed", why: 'refused by the robot: "drive 30" is not a command it knows (its firmware older than this server?)' });
  assert.equal((await run(move("d30"), { end: "out_of_range" })).why, 'refused by the robot: "drive 30": a number out of its range (-300 to 300 cm)');
  assert.equal((await run(move("g400,0"), { end: "out_of_range" })).why,
               'refused by the robot: "goto 400 0": the point is 357.0 cm from the robot (at 43, -4 cm); a goto reaches at most 300 cm');
});

test("askMap: window and pose, concurrent calls serialized, refused, not connected", async () => {
  const robot = new FakeRobot(), runner = new CommandRunner(robot, new StoredSnapshots());
  const w1 = { originX: -30, originY: -30, cellsX: 60, cellsY: 60, cells: Buffer.alloc(10800, 1) };
  const w2 = { ...w1, originX: -10, cells: Buffer.alloc(10800, 2) };
  const first = runner.askMap(), second = runner.askMap();
  await tick();
  assert.deepEqual(robot.lines, ["map #1"]); // second waits for first
  robot.emit("mapWindow", w1);
  robot.done({ end: "ok" });
  assert.deepEqual(await first, { window: w1, pose: { x: 0.43, y: -0.04, yaw: Math.PI / 6 } });
  await tick();
  assert.deepEqual(robot.lines, ["map #1", "map #2"]);
  robot.done({ end: "ok" });
  robot.emit("mapWindow", w2); // either order of mapWindow and done
  assert.equal(((await second) as { window: typeof w2 }).window.originX, -10);
  const refused = runner.askMap();
  await tick();
  robot.done({ end: "refused" });
  assert.deepEqual(await refused, { error: "the robot's map was refused" });
  robot.connected = false;
  assert.deepEqual(await runner.askMap(), { error: "robot not connected" });
});
