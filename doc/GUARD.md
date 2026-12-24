# Guard: the robot wakes the agent when something changes

**State (24 Dec 2026):** runs on the robot. The ToF, the camera and the light sensor are
tested and work ([CHANGELOG.md](CHANGELOG.md), 24 Dec). Next: "To do" below.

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
- **The light's limit stays 30 %, and only lux counts, not colour.** Daylight alone changed
  by 17 % in under a minute; a person passing changes the brightness, not the colour.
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

## How to use it (from the robot test)

- **Take 5 snapshots right after the wake, in the same background command:**
  ```sh
  ./robot guard 1800 && for i in 1 2 3 4 5; do ./robot snap; sleep 0.2; done
  ```
  Guard's own snapshot is too early to show anybody: the camera wakes it when the door only
  starts to move, so the picture shows a closed door. In the next ones the person is there. An
  agent that looks at the picture first and then snaps is 5-10 s late.
  - They come every ~0.4-1 s (Daniel wants 0.5 s; now and then one takes ~2 s, not known why).
  - If the time is over without a change, the 5 snapshots are taken too: look for
    `snapshot` in guard's own answer. The same if another command ended the guard
    (`stopped`): the CLI's exit code is 0 then too.
- **After a wake, start the next guard at once,** then look at the pictures.
- **Facing a door:** head-on, ~1.3 m away, so the whole door is in view and an opening door
  doesn't touch the robot.
- **The camera sees only legs** (it sits ~11 cm high): a person, but not who.
- Reads (`status`, `log`, `camera`, `tof`) don't end a guard; `snap` and `report` do.

## The light sensor's signal

- The sensor pulses its INT pin (GP3 on PicoA) when all four channels are ready. An
  interrupt notes the time; the main loop then reads once (`picoA/drivers/opt4048.c`): 2.48
  readings a second.
- **No fallback** to asking: without the signal there is no light reading at all. The PCB's
  INT wire works. Not tested on purpose: the signal after a power off and on.
- The log says what is wrong, every 3 s:

| Line in `robot log` | Means |
|---|---|
| `OPT4048: no new reading for 3 s: no signal on INT (GP3)` | no pulse comes: the wire, the pull-up (the Pico's own is on), or the setting |
| `OPT4048: no new reading for 3 s, though it signalled N times` | pulses come, but the reads fail or the four channels' counters differ |
| `OPT4048 no fresh coherent cycle for 3s` | the old firmware: PicoA isn't flashed yet |

## To do

**The Christmas run** (the agent; no more code needed):
1. Drive to a place that sees the tree and the free space beside it (the camera sees ~46°
   across). Check with `robot snap` and `robot camera`. Note the pose: the guard spot.
2. `robot guard 3600` with the 5 snapshots after it ("How to use it") as a background command:
   its end wakes the agent.
3. Woken: look at `robot camera <n>` of all 6 snapshots. Not a person: guard again.
4. A person: `robot tof <n>` gives the distance in each zone. Column c looks
   (4.5 − c) × 5.6° to the left. Go to a point on that line, 31 cm less than the distance
   from the robot's centre: that leaves ~25 cm to its front. Nothing within 2.5 m: drive a
   shorter way and snap again.
5. `robot steer g<x>,<y>` back to the guard spot. Always forwards: it can't see behind.
6. There and back a few times, `robot guard 15` between. No `snapshot` in the answer: calm.
7. At the guard spot turn to the old heading, guard again.

## Known limits

- Wakes for nothing: none in 10 minutes in an empty, closed room with all three sensors. Longer
  isn't tested. One known cause: a far ToF zone that flickers ([TODO.md](TODO.md), "Movement
  and watching").
- The ToF sees only what comes nearer: a door that closes, or someone walking away, doesn't
  wake it. The camera sees that, if there is light.
- The light sees a person only close in front of the robot (33 % darker, just over the 30 %);
  a second pass was missed. A lamp switched on in daylight (+8 %) doesn't wake it.
- Blinking tree lights would wake the camera all the time. Daniel's are steady.
- Someone who stands still becomes background after 1 s.
- A broken sensor just sees nothing: the answer doesn't say so, `robot log` does at the
  robot's start.
- The agent needs some seconds to look and decide: a quick person may be gone.
- The 15 cm stop counts only what the map has seen: someone stepping in close, or from the
  side, can be nearer.
- A goto reaches at most 3 m. The battery isn't measured, so how long it can guard isn't
  known.
