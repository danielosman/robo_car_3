# Guard: the robot wakes the agent when something changes

**State (24 Dec 2026):** runs on the robot. The ToF and the camera are tested and work
([CHANGELOG.md](CHANGELOG.md), 24 Dec). The light sensor's reading was changed after that:
**built and reviewed, not flashed yet, not run on the robot.** Next: the light
test, "To do" below.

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
    `snapshot` in guard's own answer.
- **After a wake, start the next guard at once,** then look at the pictures.
- **Facing a door:** head-on, ~1.3 m away, so the whole door is in view and an opening door
  doesn't touch the robot.
- **The camera sees only legs** (it sits ~11 cm high): a person, but not who.
- Reads (`status`, `log`, `camera`, `tof`) don't end a guard; `snap` and `report` do.

## The light sensor's signal (new, not run on the robot yet)

- **Before:** the main loop asked the sensor every 0.1 s, no matter what. A complete reading
  waits only ~0.1 s, so some were missed: 1.8 readings a second instead of 2.5, with gaps
  of more than 3 s.
- **Now:** the sensor pulses its INT pin (GP3 on PicoA) when all four channels are ready. An
  interrupt notes the time; the main loop then reads once (`picoA/drivers/opt4048.c`).
- **No fallback** to asking: without the signal there is no light reading at all. Whether the
  PCB's INT wire works was never tested.
- The log says what is wrong, every 3 s:

| Line in `robot log` | Means |
|---|---|
| `OPT4048: no new reading for 3 s: no signal on INT (GP3)` | no pulse comes: the wire, the pull-up (the Pico's own is on), or the setting |
| `OPT4048: no new reading for 3 s, though it signalled N times` | pulses come, but the reads fail or the four channels' counters differ |
| `OPT4048 no fresh coherent cycle for 3s` | the old firmware: PicoA isn't flashed yet |

## To do

**1. Flash** (Daniel): `build/picoA/picoA_app.uf2` onto PicoA, PicoB stays. The server can keep
running. The robot can stand anywhere: the light test needs no driving. After the flash its
position and map start from zero.

**2. The light test** (the agent runs the commands in `pc/robot/`; Daniel switches the lamp,
and starts and stops the server). Keep the answers. Tell Daniel each time when to switch, and
wait for him.

1. **The right firmware, and the signal:** `./robot log 40`. The "robot connected" line gives
   the firmware's date: 24 Dec 13:36 or later. No `OPT4048` error line from the table above.
   WiFi connects as before (it shares the interrupt).
2. **The reading rate:** `./robot snap`, wait 30 s, `./robot snap`, then the script below.
   Good: ~2.5 a second. Before the change: 1.8.
3. **Power off and on** (Daniel), then 1 and 2 again. The flash alone doesn't restart the sensor,
   so both cases count.
4. **Is the lamp strong enough?** `./robot snap; ./robot light` with the lamp on, then off. The
   lux must differ by more than 30 % of the first value, both ways. If not (daylight): close
   the curtains, or turn the robot to the lamp.
5. **Calm:** `./robot guard 60 light`, nobody touches the lamp: after 60 s `ok` without
   `snapshot`.
6. **Lamp off:** `./robot guard 120 light` in the background, wait ~10 s (it learns the
   light's average), then Daniel switches the lamp off. Good: `snapshot` within ~1 s, and
   the printout `Light changed: <new> lux, was <old> lux`.
7. **Lamp on:** the same from dark to light.
8. 6 and 7 three times each. Note every pair of lux values and any wake that came late or not
   at all.
9. **A shadow: does somebody walking between the robot and the window wake it?** By day, the
   window the main light, the lamp off, the robot close to the window. Two parts, because a
   guard that doesn't wake gives no lux values:
   - **How much darker (no guard):** `./robot snap; ./robot light` with nobody there, then with
     Daniel standing between the robot and the window. Note both lux values and the
     difference in %.
   - **Does it wake:** `./robot guard 60 light` with the 5 snapshots after it ("How to use it"),
     wait ~10 s, then Daniel walks through once, slowly. Again, quickly. A wake: the printout
     gives the lux before and after (`Light changed: <new> lux, was <old> lux`), and `robot
     light <n>` of the 5 snapshots how it went on. No wake: note that, with the difference
     from the first part.
   - To compare: standing ~0.9 m in front of the robot, not in its light, Daniel changed it by
     only 3-6 % (24 Dec).

Only `light` in these guards: the camera sees the lamp too and would wake first.

The reading rate, from the readings' numbers in the stored snapshots of the newest boot (it
reads a copy of the database, in `pc/robot/`):
```sh
D=$(mktemp -d); cp recordings/robot2.duckdb* "$D"/; DB="$D/robot2.duckdb" node --input-type=module -e '
import { DuckDBInstance } from "@duckdb/node-api";
const c = await (await DuckDBInstance.create(process.env.DB)).connect();
const rows = (await c.runAndReadAll(`select sequence, hex(bytes), hex(color_raw) from snapshots where color_raw is not null
  and boot_id = (select boot_id from snapshots order by arrived_at desc limit 1) order by sequence`)).getRows();
let last;
for (const [n, bytes, raw] of rows) {
  const at = bytes.indexOf(raw), head = Buffer.from(bytes.slice(at - 18, at), "hex");
  const now = { n, us: head.readUInt32LE(0), reading: head.readUInt32LE(4) };
  if (last && now.reading > last.reading) {
    const s = ((now.us - last.us) >>> 0) / 1e6;
    console.log(`snapshot ${last.n} to ${n}: ${((now.reading - last.reading) / s).toFixed(2)} readings a second over ${s.toFixed(1)} s`);
  }
  last = now;
}'
```

**3. After the light test:** set the light's 30 % from what was seen (the lamp, the shadow); the results to
[CHANGELOG.md](CHANGELOG.md); commit when Daniel asks.

**4. Still to try with guard:**
- `robot guard 600`, and in another terminal `robot steer r30`: the guard answers `stopped`,
  then the robot turns. (With `snap` instead of `steer` it worked.)
- `robot guard 3600` in an empty room: it should last the hour, with the wheels off. So far:
  10 minutes.
- ToF only, in the dark.

**5. The Christmas run** (the agent; no more code needed):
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
- Blinking tree lights would wake the camera all the time. Daniel's are steady.
- Someone who stands still becomes background after 1 s.
- A broken sensor just sees nothing: the answer doesn't say so, `robot log` does at the
  robot's start.
- The agent needs some seconds to look and decide: a quick person may be gone.
- The 15 cm stop counts only what the map has seen: someone stepping in close, or from the
  side, can be nearer.
- A goto reaches at most 3 m. The battery isn't measured, so how long it can guard isn't
  known.
