# The motor fault of 24 Dec 2026

**Not solved.** On 24 Dec one right wheel stopped following. On 30 Dec the robot drove
without a fault. Most likely: one right wheel's motor, encoder or wiring, with a contact that
comes and goes. Which wheel, and which part, isn't known.

## What happened on 24 Dec

Boot `6f3dba4e`, log `pc/robot/logs/2026-12-24-13-42-48.log` (from line 8001).

- The robot drove from 17:18 to 19:02 with no motor fault, then stood still for 20 minutes.
- From 19:22 five of seven moves were stopped by PicoB: "right wheels not following
  (jam/encoder)". Never the left side.
- That stop means: at least one right wheel ran below a quarter of its target speed for 1 s.
- Daniel: the whine of the motors was different just before the problems; he doesn't think
  it was rougher. Nothing blocks the wheels (no hair).

| Move | Time | Asked | Result | Moved | Turned |
|---|---|---|---|---|---|
| 165 | 19:22:52 | turn -5° | ok | 1 cm | -6° |
| 166 | 19:22:55 | drive 68 cm | wheels | 8 cm | +2° |
| 167 | 19:23:12 | drive -8 cm | wheels | 5 cm | -1° |
| 168 | 19:30:34 | drive 10 cm | wheels | 6 cm | +1° |
| 169 | 19:30:37 | turn 15° | ok | 1 cm | +16° |
| 170 | 19:30:40 | turn -15° | wheels | 1 cm | -14° |
| 171 | 19:30:43 | drive -8 cm | wheels | 5 cm | 0° |

## What happened on 30 Dec

Boot `f8d805b2`, the same firmware, on the floor. The battery gave 6.43 V before the drive
(measured by Daniel); not charged or changed since 24 Dec. 14 moves, about 90 seconds, all ok; the motors sounded better (Daniel).

| Moves | Asked | Result |
|---|---|---|
| 1-4 | drive 20, -10 cm; turn 30°, -30° | all ok |
| 5-10 | drive 40, -40 cm; turn 90°, -90°, -90°, 90° | all ok |
| 11-14 | drive 40, -40 cm; turn 180°, -180° | all ok |

## What the data says

**The right side pushed ahead of the left in the failed drives.** The turn is from the gyro,
~1.2 s after the move began (+ is left):

| Drive | Direction | Turned | Which side was ahead |
|---|---|---|---|
| 166 | forward | +1.7° | right |
| 168 | forward | +0.9° | right |
| 167 | backward | -0.9° | right |
| 171 | backward | -0.5° | right |
| 12 good drives of both days | both | at most 0.2° | none |

- This fits **one** right wheel not counting. Both right motors get the same power, set from
  the average of their two encoders. One wheel at 0 makes the average low, so the robot gives
  both more power, and the good wheel pushes that side ahead.
- It doesn't fit a right side that is weak as a whole: the robot would turn the other way.
- It can't tell a dead motor from a dead encoder: both make the count low.

**Turn -15° (170) was slower than good ones.** °/s, every 0.1 s from 0.3 s after the start:

| Turn | °/s |
|---|---|
| 170, failed | 5 22 18 17 16 16 14 12 11 11 11 |
| 46, good (-14°, 24 Dec) | 9 24 25 20 15 13 10 10 10 10 9 |
| 169, passed (15°) | 7 27 24 19 15 12 11 10 10 9 9 |
| 95, good (16°, 24 Dec) | 8 26 27 20 17 13 10 9 9 9 9 |

- The fall to ~10 °/s is normal: the robot slows down before its target.

**Shaking** (spread of the IMU's acceleration during the move, g):

| Moves | Drives | Turns |
|---|---|---|
| good, 24 Dec 17:00-19:02 (middle value) | 0.007-0.008 | 0.020-0.036 |
| good, the same hours (worst) | 0.014 | 0.062 |
| 30 Dec (middle value) | 0.007 | 0.026 |
| failed: 166, 167, 168, 171 | 0.021, 0.011, 0.014, 0.006 | |
| failed: 170 | | 0.012 |

- 30 Dec is like the good moves: no sign of worn gears.
- 166 shook more than any good drive that day; the other failed ones didn't.

## The possible causes

| Cause | For | Against |
|---|---|---|
| one right motor, its wire or its driver channel | only the right side; the changed whine | works again on 30 Dec, so it comes and goes |
| one right encoder or its wire | only the right side | the whine must then come from the extra power |
| low battery | 6.43 V is low if it is two lithium-ion cells (3.2 V each) | only the right side failed, and it pushed ahead; the same battery, not charged, drove fine on 30 Dec (a rest can bring a little back) |

- **Dropped:** "the turns faded, so the power was weak" (first reading, 30 Dec). Good 15°
  turns fade the same way.
- **Not recorded, so not known:** each wheel's own speed, the motors' power, the battery's
  voltage. The motors before October had a similar fault, at the front right
  ([CHANGELOG.md](CHANGELOG.md), 4 Oct).

## What is left

1. Charge the battery, so it is out of the question.
2. Run each wheel alone. The test is in `picoB_bringup` (built, not run on the robot yet):
   - The robot on a box, wheels free, battery on, PicoB on USB. Flash
     `build/picoB/picoB_bringup.uf2`, open a serial monitor.
   - `1` `2` `3` `4` run LF, LR, RF, RR: up to full power in 3 s, then held for 5 s even if
     the wheel stands still. `r` reverses the next ones, `s` stops.
   - Move the right motors' cables gently while they run: a loose contact shows.
   - Afterwards flash `build/picoB/picoB_app.uf2` again.

   | The wheel | Its count | Look at |
   |---|---|---|
   | stands still | 0 | motor, its wire, the driver |
   | turns | 0 | encoder, its wire |
   | starts late or turns slowly | low | weak motor, battery |
   | turns well | normal | it fails only sometimes: repeat it warm, or on the floor |

3. If the fault comes back while driving: look which right wheel stands still, and measure
   the battery while the wheels turn.

## Ideas for the firmware (nothing built, Daniel decides)

**Would more power fix it?** Only if the motor is weak or sticks. It can't fix a broken
contact or a dead encoder. It does give data in every case: if the wheel starts, it was stuck
or weak; if its count stays 0 at full power, it is the wiring, the driver, the motor or the encoder.

**Now:** the robot already adds power when a side is slow, but the same to both wheels of the
side, from their average. The failing wheel gets no extra of its own. After 1 s all stops.
Each wheel has its own power pin, so one wheel can get more (the direction is shared per side).

| | Idea | What it gives | Cost |
|---|---|---|---|
| A | **Say more at a wheel stop:** the four wheels' speeds and both sides' power over the last second, as log lines | which wheel, and whether it stopped at once or faded | small, PicoB only |
| B | **Push the failing wheel:** when one wheel lags for ~0.3 s, raise that wheel alone to full power for up to ~2 s; stop only if it still doesn't follow. Log the power at which it started | may free a sticking motor; tells stuck from dead | medium, PicoB only |
| C | **A wheel test over WiFi:** `picob wheel rf 100 3` (which, % power, seconds) | the one-wheel test without a USB cable or flashing, right when it fails | medium; must stop by itself |
| D | **Measure the battery** (the BT_SNS wire, [TODO.md](TODO.md), "Battery watch") | rules the battery in or out | a wire and code |
| E | **Drive on with three wheels** | gets the robot home | hides the fault; not now |

**Suggested:** A first, then B. A alone would have named the wheel on 24 Dec.

**Limits for B:**
- With a dead encoder the wheel is fine and would run too fast: watch the gyro, and stop if
  the robot turns away.
- Pushing against something real: a short time limit, and one push per move. A blocked motor
  takes 0.6 A, the driver allows 1.2 A.
- The tilt stop and the stop when drive commands end stay as they are.
