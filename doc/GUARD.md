# Guard: the robot wakes the agent when something changes

**State (24 Dec 2026):** built, reviewed, all tests without the robot pass. **Not flashed
and not run on the robot yet.** Next: "To do" below.

**Why:** guard the presents under the Christmas tree. The robot stands and watches; when
something changes it wakes the agent, and the agent decides what to do.

## The command

`robot guard <seconds> [tof] [camera] [light]` (1 to 3600 s; no sensor named: all three):

- It stands still, motors off, until a sensor sees a change. Then it takes a snapshot and
  ends. It never drives.
- Other queued commands (`steer`, `snap`, the page's buttons) end it, then run. Reads
  (`status`, `camera`, `tof`, ...) don't.

The answers:
```
a change:    {"command":"guard 600","result":"ok","pose":{...},"snapshot":13,"printout":["... Movement (ToF): 6 zones, -12 deg ..., 1.40 m"]}
time over:   {"command":"guard 600","result":"ok","pose":{...},"printout":[]}
ended:       {"command":"guard 600","result":"stopped","pose":{...},"printout":[]}
```

What counts as a change:

| Sensor | Rule |
|---|---|
| `tof` | something nearer than the learned background, up to ~2.5 m; works in the dark |
| `camera` | a block of the picture (20 × 15 blocks) off its normal brightness by 4 × its noise; needs light |
| `light` | 30 % (at least 1 lux) off its slow average in 2 readings in a row (~1 s) |

For `tof` and `camera`: 2 of the last 4 frames with a neighbour, or 3 of 4 alone. These
rules were there before (`watch`); only `light` is new.

## Decisions (Daniel, 24 Dec)

- **Guard only waits and takes a snapshot.** The reaction (drive to the person, how close,
  how often) is the agent's and never part of the command.
- **The Pico finds the change itself.** No stream of pictures to the PC for an agent to
  compare.
- **The existing movement rules stay as they are.** Dropped: "at least 3 touching blocks"
  (too rigid).
- **No new answer field for the sensor** (a `woke` list was proposed and dropped). The
  answer is `snap`'s, and `printout` says what was seen. So the messages between the robot
  and the PC didn't change (wire version 8).
- **The robot's own stop before obstacles stays 15 cm.** The 25 cm to a person is the
  agent's choice. Dropped: 25 cm for every drive.
- **`watch` stays separate:** it turns the robot towards movement, guard doesn't.
- **The printout looks messy** ("(+ = left)" in every answer): used as it is for now, to be
  fixed later ([CLI_API_PLAN.md](CLI_API_PLAN.md), "To do, to be discussed").

## How it is built

- **Not a move:** a move sends every ToF frame and imu record to the PC; a guard of an hour
  would fill the database.
- **`picoA/app/guard.c`:** waits; at a change asks for a snapshot under its own command
  number, so the snapshot's answer is guard's answer.
- **`watch_sees()` (`watch.c`):** the one place that says "this sensor sees a change now",
  only while the robot stands still. The light's rule is there too (`watch_light()`).
- **`commands.c`:** a move, `stop`, `mode idle` or another guard ends it, and it is answered
  first. `guard 0` only ends it (the PC sends that; the CLI doesn't take it).
- **`pc/robot/src/api/queue.ts`:** a command that comes while a guard runs sends `guard 0`,
  then runs; it isn't dropped. If the robot restarted, the guard answers `failed` at once;
  if it doesn't answer its end within 12 s, it is given up.
- **`runner.ts`:** a snapshot not stored 10 s after the robot's answer was cut by WiFi:
  `failed`. Command numbers start at a random number at each server start, so an old
  guard's late answer can't pass for a new command's.
- **`cli.ts`:** uses `node:http`, because `fetch` gives up after 5 minutes.

## Tested without the robot

- Host tests: `test_commands` (every way a guard ends, with the real `guard.c`),
  `test_watch` (ToF, light: a step, a flash, dusk, a dark room, another place, the clock's
  wrap).
- Server tests: the queue giving way, a lost guard, a cut snapshot, the fake robot.
- A guard of 5½ minutes through the CLI against the fake robot.

## To do

**1. Flash and start** (Daniel): `build/picoA/picoA_app.uf2` onto PicoA, PicoB stays. Restart
the server. The robot on the floor, battery on, ~2 m free ahead.

**2. The robot test** (the agent runs the commands in `pc/robot/`, Daniel walks and
switches the lamp). Keep the answers:
1. `robot guard 60`, nobody moves: after 60 s `ok` without `snapshot`. Woken earlier: the
   printout says by which sensor.
2. `robot guard 60 tof`, walk past at 1-2 m: at once a `snapshot` and "Movement (ToF)".
   `robot camera` shows you.
3. `robot guard 60 camera`, walk past at 3-4 m: "Movement (camera)".
4. `robot guard 60 light`, the lamp off; again, the lamp on: "Light changed" both times,
   within ~1 s.
5. `robot guard 600`, and in another terminal `robot steer r30`: the guard answers
   `stopped`, then the robot turns.
6. `robot guard 3600` in an empty room: it should last the hour. The wheels stay off.

**3. The Christmas run** (the agent; no more code needed):
1. Drive to a place that sees the tree and the free space beside it (the camera sees ~46°
   across). Check with `robot snap` and `robot camera`. Note the pose: the guard spot.
2. `robot guard 3600` as a background command: its end wakes the agent.
3. Woken: look at `robot camera <n>`. Not a person: guard again.
4. A person: `robot tof <n>` gives the distance in each zone. Column c looks
   (4.5 − c) × 5.6° to the left. Go to a point on that line, 31 cm less than the distance
   from the robot's centre: that leaves ~25 cm to its front. Nothing within 2.5 m: drive a
   shorter way and snap again.
5. `robot steer g<x>,<y>` back to the guard spot. Always forwards: it can't see behind.
6. There and back a few times, `robot guard 15` between. No `snapshot` in the answer: calm.
7. At the guard spot turn to the old heading, guard again.

**4. After the test:** set the light's 30 % from what was seen; what to do about false
wakes, if there are many; move the results to [CHANGELOG.md](CHANGELOG.md).

## Known limits

- How often it wakes for nothing isn't known. One known cause: a far ToF zone that flickers
  ([TODO.md](TODO.md), "Movement and watching").
- Blinking tree lights would wake the camera all the time. Daniel's are steady.
- Someone who stands still becomes background after 1 s.
- A broken sensor just sees nothing: the answer doesn't say so, `robot log` does at the
  robot's start.
- The agent needs some seconds to look and decide: a quick person may be gone.
- The 15 cm stop counts only what the map has seen: someone stepping in close, or from the
  side, can be nearer.
- A goto reaches at most 3 m. The battery isn't measured, so how long it can guard isn't
  known.
