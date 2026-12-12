# Communication: PC, PicoA, PicoB — plan (12 Dec 2026)

Asked (Daniel, 12 Dec): debug data only when asked, on both Picos; no reflash every
15 minutes to try something; design the protocols as if this were the need from day
one. Status: **flashed and checked on the robot (CHANGELOG, 12 Dec).**

## What the robot needs to say, and to whom

| Kind | What | From → to | How often |
|---|---|---|---|
| Control | motors on or off, speed and turn rate | A → B | all the time (B stops if it hears nothing) |
| State | pose, speeds, tilt, motors on, why stopped | B → A | 50 a second |
| Measurements | IMU records; ToF frames, snapshots | B → A → PC | during moves |
| Commands | moves, snap, map, set, get, report, ... | PC → A | when sent |
| **PicoB's console** | a text command to PicoB, and its answer lines | PC → A → B | when asked |
| **Events** | a safety stop and what led to it | B → A → PC | when it happens, once |

The rule: **debug data is an answer or an event, never a stream.** Counters and
settings sit in the Pico's memory until asked.

## The design

### 1. PicoB's console, through PicoA

- `robot picob <text>` (up to 40 characters: the wire's 46 less "picob "). PicoA does
  not read the text; it passes it on and waits for done. **A new PicoB command needs a
  PicoB flash only**: not PicoA's, not the PC's.
- PicoB answers with **lines**, then **done** (ok or refused, and how many lines it
  sent). It runs a command start to end at once (a command never waits), so its lines
  and done go back to back.
- PicoA's answer to the PC: ok; refused (PicoB said why); `picob_lost` (no done within
  1 s: "PicoB didn't answer; it may have run"). Lines missing (done's count is more than
  PicoA got): PicoA says how many. One `picob` at a time: another while one waits is
  refused as busy. The wire (wire.h) doesn't change.
- PicoB's commands:
  - `report`: the gyro bias; IMU records lost and skipped; whether its settings are
    still the power-up values; the **tilt watch** since the motors last went on
    (samples, those outside the gravity band, those clipped, the accelerometer's
    length, the largest pitch and roll).
  - `get`: every setting, with value, unit and range.
  - `set <name> <value>`: one setting, until PicoB restarts (nothing stored).
- PicoA keeps `status` (`robot report`).

### 2. Settings on both Picos, the same way (agreed, Daniel)

- A setting is a named number in its module, with a range, and whole or not
  (`common/setting.h`). Each module lists its own. One shared piece (`common/setting.c`)
  finds a name and checks a value, and writes the answer's text; each Pico prints it its
  own way (PicoB as LOG lines, PicoA as console lines with the wire answer).
- Three names, three owners:
  - `robot config auto_snap|correct`: the PC server's own.
  - `robot set <name> <value>`, `robot get`: PicoA's: `pre_ms`, `post_ms` (0-2000,
    whole).
  - `robot picob set <name> <value>`, `robot picob get`: PicoB's. `tilt_max_deg` 15 and
    `tilt_time_s` 0.3 (drive); `tilt_tau_s` 0.5, `gravity_min_g` 0.85, `gravity_max_g`
    1.15 (odometry).
- A setting lasts until its Pico restarts (nothing stored). The PC keeps none of them:
  `robot get` asks.
- A setting is for a value we try out. Once settled, it can become a constant again.

### 3. The link between the Picos (version 8)

| Message | From → to | What |
|---|---|---|
| HELLO | both ways | the version check |
| CONTROL | A → B | motors on, a request number, speed, turn rate. Sent at once when the motors switch, and every 50 ms; repeating is the retry. |
| ODOMETRY | B → A | the state, 50 a second |
| IMU | B → A | each record |
| LOG | B → A | answer lines and events |
| COMMAND | A → B | id, text |
| DONE | B → A | id, ok, lines sent |

- **CONTROL's rules:**
  - PicoB acts on a new request number. A safety stop stays until the number changes.
    On a new number with motors on, it switches the motors on first, then takes the
    speed (switching on zeroes the speed).
  - **Once PicoA sees a safety stop, its CONTROL says motors off, speed 0**, until the
    next move switches them on. So a PicoB that restarts after a stop never switches
    the motors on by itself.
  - A PicoB that restarts mid-move without a stop (a brownout) gets the repeated motors
    on and goes on driving (Daniel, 12 Dec: fine).
- **The send buffer** (`link.c`) is 2 KB, so a report's lines fit with
  the IMU and odometry traffic.

### 4. The PC

- `robot picob <text>`: queued like `report`; its printout is PicoB's lines.
- A printout holds the robot's lines from when its command goes to the robot until
  its answer (`queue.ts`'s started hook), also when refused (the lines say why). For
  `picob` that is PicoB's lines (`B: `) and PicoA's own about it (lines lost, no answer).
- `robot report`'s help says PicoB's numbers are now in `robot picob report`.

### 5. Left out until needed

- **Raw IMU** (each sample, 416 a second): only if the tilt watch can't explain the
  stops. It would need PicoA's batching, the PC's counts and the database to take
  another record rate.

## Left

1. The tilt test ([DRIFT_FIX_AND_CAMERA_CALIBRATION_PLAN.md](DRIFT_FIX_AND_CAMERA_CALIBRATION_PLAN.md),
   Left, 1).
