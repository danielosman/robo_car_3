// The robot now, from its live feed (link.ts): the connection, the newest status, the
// boot (from hello). The statuses are stored by main.ts (store.ts, status).
import type { LivePose, RobotStatus } from "./link.ts";

export class LiveRobot {
  status: RobotStatus = { state: "waiting" };
  pose: LivePose | null = null;
  boot: string | null = null;

  get connected(): boolean { return this.status.state === "connected"; }

  setStatus(s: RobotStatus): void { this.status = s; }

  setBoot(boot: string): void { this.boot = boot; }

  setPose(p: LivePose): void { this.pose = p; }
}
