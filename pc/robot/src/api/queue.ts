// The one queue every action goes through, whoever sent it: one at a time, in the
// order they arrived. Anything that doesn't end ok empties it: the commands still
// waiting are answered "dropped"; a move's own snap still runs first, so the newest
// snapshot shows where the robot ended up. Stop skips the queue and empties it. Every
// answer goes to the sender and to everyone (the log). A guard gives way: a command that
// comes while it runs (or waits behind it) ends it, and then runs.
import { commandText, END_GUARD, isMove, type Command } from "./commands.ts";
import { failed, type Answer, type Outcome, type Sender } from "./answers.ts";
import type { Runner } from "./runner.ts";
import type { MapWindow, Pose } from "../link.ts";

type Tell = (a: Answer) => void;
interface Job { command: Command; sender: Sender; tell: Tell; settle: () => void; started?: (c: Command) => void; giveUp?: (o: Outcome) => void }
const GUARD_ANSWER_MS = 12_000; // a guard that was ended answers within this (its snapshot may be on its way)
export interface QueueState { running: string | null; waiting: string[] }

export class CommandQueue {
  private jobs: Job[] = [];
  private running: Job | null = null;
  private ending: Job | null = null; // the guard already told to end
  private runner: Runner;
  private everyone: (a: Answer, sender: Sender) => void;
  private guardAnswerMs: number;

  constructor(runner: Runner, everyone: (a: Answer, sender: Sender) => void, guardAnswerMs = GUARD_ANSWER_MS) {
    this.runner = runner;
    this.guardAnswerMs = guardAnswerMs;
    this.everyone = everyone;
  }

  // Queues the commands; resolves once each has been answered. started: each as it goes
  // to the robot (before its answer; not for one dropped).
  submit(commands: Command[], sender: Sender, onAnswer: Tell, started?: (c: Command) => void): Promise<void> {
    const tell = this.teller(sender, onAnswer);
    const settled = commands.map(command => new Promise<void>(settle => this.jobs.push({ command, sender, tell, settle, started })));
    this.endGuard(END_GUARD);
    void this.work();
    return Promise.all(settled).then(() => {});
  }

  // Stop: at once, past whatever runs; the queue is emptied.
  async stop(sender: Sender, onAnswer: Tell): Promise<void> {
    const command: Command = { name: "stop", values: [] };
    this.dropWaiting("stop");
    this.teller(sender, onAnswer)({ command: "stop", ...(await (this.endGuard(command) ?? this.runner.run(command))) });
  }

  // The robot started again: a guard it was running is gone and would never answer.
  robotRestarted(): void { if (this.running?.command.name === "guard") this.running.giveUp?.(failed("the robot restarted")); }

  // Asks the robot for its 6 x 6 m sliding window right now (robot map --robot), past
  // the move queue so it can be read during a move (serialized by runner.askMap).
  askMap(): Promise<{ window: MapWindow; pose: Pose | null } | { error: string }> {
    return this.runner.askMap ? this.runner.askMap() : Promise.resolve({ error: "robot not connected" });
  }

  state(): QueueState {
    return { running: this.running && commandText(this.running.command), waiting: this.jobs.map(j => commandText(j.command)) };
  }

  private teller(sender: Sender, onAnswer: Tell): Tell { return a => { onAnswer(a); this.everyone(a, sender); }; }

  // Ends the running guard with `command`, once; its outcome, or null if no guard runs. A
  // guard that still doesn't answer (the robot lost it) is given up, so nothing waits for it.
  private endGuard(command: Command): Promise<Outcome> | null {
    const guard = this.running;
    if (guard?.command.name !== "guard" || this.ending === guard) return null;
    this.ending = guard;
    const ended = this.runner.run(command);
    void ended.then(() => setTimeout(() => guard.giveUp?.(failed("no answer")), this.guardAnswerMs).unref());
    return ended;
  }

  private async work(): Promise<void> {
    if (this.running) return;
    let ended: string | null = null; // a move that didn't end ok: after its snap, the rest goes
    for (let job; (job = this.jobs.shift());) {
      this.running = job;
      job.started?.(job.command);
      const givenUp = new Promise<Outcome>(resolve => { job.giveUp = resolve; });
      const ran = this.runner.run(job.command);
      if (this.jobs.length) this.endGuard(END_GUARD);
      const answer: Answer = { command: commandText(job.command), ...(await Promise.race([ran, givenUp])) };
      this.running = null;
      job.tell(answer);
      job.settle();
      const gaveWay = job.command.name === "guard" && answer.result === "stopped";
      const why = answer.result === "ok" || gaveWay ? null : `${answer.command} ended: ${answer.result}`;
      if (why && isMove(job.command) && this.jobs[0]?.command.auto) ended = why;
      else if (why ?? ended) { this.dropWaiting((why ?? ended)!); ended = null; }
    }
  }

  private dropWaiting(why: string): void {
    for (const job of this.jobs.splice(0)) {
      job.tell({ command: commandText(job.command), result: "dropped", why });
      job.settle();
    }
  }
}
