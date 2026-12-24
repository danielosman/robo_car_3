// The help the CLI prints and the API serves (GET /api/robot/help[/<command>]): short
// sentences an agent can steer the robot from.
import { MOVES } from "./commands.ts";
import { LIMITS } from "./firmware.ts";
import { READS } from "./reads.ts";
import { OBJECT_COMMANDS } from "../objects/api.ts";

const UNITS = `Units: distances and positions in cm, angles in degrees (+ is left), picture positions in
pixels, WiFi in dBm, light in lux.

The map frame: x points forward from where the robot was at power-up, y to its left.
pose is where the robot is: {"x":51,"y":0,"yaw":30} is 51 cm forward, facing 30° left.`;

const ANSWERS = `Every queued command answers one JSON line when it ends, in order:
  {"command":"steer d50","result":"ok","pose":{"x":51,"y":0,"yaw":0},"moved":50,"rotated":0}
  {"command":"snap","result":"ok","pose":{"x":51,"y":0,"yaw":0},"snapshot":2}
result is one of:
  ok           it did what was asked
  obstacle     a move stopped early, before an obstacle on the map
  stopped      robot stop ended it (a guard: any other queued command)
  safety_stop  the robot stopped itself; why says tilt, wheels or no drive commands.
               A tilt stop's tilt watch (B: Tilt watch, Clipped, Length) is in robot log.
  failed       why says what went wrong (a bad number, robot not connected, no answer...)
  dropped      it never ran, because a command before it didn't end ok
After anything that isn't ok, the queue is emptied. A move's own snap still runs first,
so the newest snapshot shows where the robot ended up. Look at it before going on.
moved is cm in a straight line from where the move started; rotated is degrees turned.`;

const STEER = `robot steer <moves> [--no-wait]

Moves the robot. The moves run one after the other, after anything already queued
(also the web page's commands). Spaces between moves are optional.
  robot steer r30d50       turn 30° left, then drive 50 cm
  robot steer g120,40      go to x 120, y 40 on the map
  robot steer d-40 w60     drive 40 cm backwards, then watch for a minute

${MOVES.map(m => {
  const values = m.values.map(v => `${v.min}..${v.max}`).join(",");
  return `  ${(m.letter + values).padEnd(18)} ${m.does}`;
}).join("\n")}

Every move needs its numbers. Each stands still 200 ms before and after (robot set
pre_ms, post_ms); the robot sends its ToF frames and imu records meanwhile (robot frames
and robot imu show them).
With auto_snap on (the default, robot config), a snap runs after each move, with its
own answer line.
--no-wait answers only {"queued":[...]} and returns; the answers are in robot log.
Ctrl-C leaves the moves queued; robot stop stops them.

${ANSWERS}`;

const ACTIONS_HELP: Record<string, string> = {
  snap: "robot snap\n\nTakes a snapshot: the camera picture, the ToF frame, the light, the map, the pose. It is saved,\n" +
        "and its number comes back. Read it with robot map, tof, camera, light and features.",
  guard: `robot guard <seconds> [tof] [camera] [light]

Stands still, motors off, until something changes around the robot, then takes a snapshot and
ends. It never drives: what to do next is up to you. At most ${LIMITS.guardMaxS} s.
  robot guard 600             any sensor, for up to 10 minutes
  robot guard 600 tof light   only these two
What counts as a change:
  tof      something nearer than before, up to about 2.5 m away; works in the dark
  camera   a part of the picture gets brighter or darker; needs light
  light    it gets 30% brighter or darker within about a second
The answers:
  a change   "result":"ok" with "snapshot": its number (robot camera, tof, light read it);
             printout says which sensor saw what
  no change  "result":"ok" without a snapshot: the time is over
  ended      "result":"stopped": another queued command came (steer, snap, another guard...),
             also from the web page; that command then runs. Reads (status, camera...) don't end it.
A sensor that isn't working sees nothing, so it can't end a guard; robot log says at the
robot's start if one isn't.
It answers only when it ends: run it in the background to be woken by it.`,
  stop: "robot stop\n\nStops the robot at once: motors off, mode idle. It skips the queue, and everything waiting is\n" +
        "dropped. The move it interrupted answers \"stopped\".",
  clear_map: "robot clear_map\n\nClears the map. The path on the map starts again from here.",
  mode: "robot mode idle|manual\n\nidle: the robot stands with the motors off. manual: commands steer it (after power-up).\n" +
        "A move in idle switches to manual.",
  report: "robot report\n\nAsks the robot (PicoA) for its status printout and answers it as printout: the link to\n" +
          "PicoB, the WiFi and the server lanes (what was dropped), the loop's worst time, the ToF rate, RAM free, the\n" +
          "moves ended, the IMU records received and lost on PicoA. PicoB's own numbers: robot picob report.\n" +
          "Everything the robot prints is also in robot log.",
  get: "robot get\n\nThe robot's (PicoA's) settings as printout: name, value, unit, range. pre_ms, post_ms: how long it stands\n" +
       "still before and after each move (200 ms each at power-up). PicoB's: robot picob get.",
  set: "robot set <name> <value>\n\nSets one of the robot's (PicoA's) settings until it restarts, from the next move on:\n" +
       "  robot set pre_ms 300\nThe robot checks the name and the range; refused, its printout says why.",
  picob: "robot picob <text>\n\nOne of PicoB's commands, passed on as typed (at most 40 characters); PicoB's lines are the\n" +
         "printout. PicoB's commands are its own (picoB/app/console.h), so a new one needs only a PicoB flash:\n" +
         "  robot picob report                the gyro bias; IMU records lost; the tilt watch since the motors last went on\n" +
         "                                    (each move): samples, those outside gravity_min_g..gravity_max_g, clipped,\n" +
         "                                    the acceleration's length (g), the largest pitch and roll (deg)\n" +
         "  robot picob get                   PicoB's settings: tilt_max_deg, tilt_time_s, tilt_tau_s, gravity_min_g, gravity_max_g\n" +
         "  robot picob set tilt_time_s 0.5   one of them, until PicoB restarts\n" +
         "picob_lost: PicoB isn't connected, or didn't answer within 1 s (the command may have run).",
  check: "robot check <moves>\n\nSays what drive, rotate and goto would do on the PC's map at the newest snapshot. Nothing moves.\n" +
         "Each move is checked from where the one before would end. The answers look like steer's.\n" +
         "  robot check d80 r90 g120,40",
};

function general(): string {
  // The help's first sentence (not cut at "e.g."), wrapped at 100 columns under the
  // description column; a usage too long for its column gets a line of its own.
  const line = (r: { usage: string; help: string }) => {
    const first = r.help.replace(/\s+/g, " ").split(/(?<!e\.g)(?<=\.) /)[0];
    const lines = [""];
    for (const word of first.split(" ")) {
      if (lines.at(-1)!.length + word.length + 1 > 100 - 35 && lines.at(-1)) lines.push("");
      lines[lines.length - 1] += (lines.at(-1) ? " " : "") + word;
    }
    const pad = "\n" + " ".repeat(35), text = lines.join(pad);
    return r.usage.length > 26 ? `  robot ${r.usage}${pad}${text}` : `  robot ${r.usage.padEnd(26)} ${text}`;
  };
  const reads = Object.values(READS).map(line), objects = Object.values(OBJECT_COMMANDS).map(line);
  return `robot: steers the RoboCar and reads what it saw. Talks to the robot server
(ROBOT_API, default http://127.0.0.1:8081; npm start in pc/robot/).
It is ./robot in pc/robot/ (not on the PATH unless linked: see that file).
Each command and its words as separate arguments: robot picob report.

Queued, one at a time, in order:
  robot steer <moves>              Moves the robot (robot steer --help).
  robot snap                       Takes a snapshot.
  robot guard <s> [sensors]        Stands still until something changes, then takes a snapshot
                                   (robot guard --help).
  robot clear_map                  Clears the map.
  robot mode idle|manual           Sets the mode.
  robot get                        The robot's settings (pre_ms, post_ms).
  robot set <name> <value>         Sets one: robot set pre_ms 300.
  robot report                     The robot's own counters: link, loop time, ToF rate, RAM, IMU.
  robot picob <text>               One of PicoB's commands: report, get, set <name> <value>.
  robot stop                       Stops at once, skipping the queue; drops what waits.

At once:
  robot check <moves>              Says what moves would do on the map; nothing moves.
${reads.join("\n")}

Objects on the map (the vision model; at once, any snapshot):
${objects.join("\n")}

n is a snapshot's number; without it, the newest snapshot.
robot <command> --help says more about one command.

${UNITS}

${ANSWERS}`;
}

// The help for one command, or everything; null for an unknown name.
export function help(name?: string): string | null {
  if (name === undefined) return general();
  if (name === "steer") return `${STEER}\n\n${UNITS}`;
  if (ACTIONS_HELP[name]) return ACTIONS_HELP[name];
  const r = READS[name] ?? OBJECT_COMMANDS[name];
  return r ? `robot ${r.usage}\n\n${r.help}\n\n${UNITS}` : null;
}
