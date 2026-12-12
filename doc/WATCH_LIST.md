# Watch list

Problems seen once, without a cause found. When one happens again, add a line under it:
the date, the boot, what was going on. Fix only when it repeats, or once the cause is clear.

## The camera stops sending pictures

- **What:** the camera's frame counter stops; every snap after it sends the same old picture
  and says ok. The ToF, the link and the motors go on. Gone after a power-up.
- **How it shows now:** the log notes `snapshot N: its picture is X s old (camera frame F):
  the camera has stopped sending pictures` (on the page and in `robot log`).
- **What to note:** what happened just before (a hand at the robot, a bump, a cable moved),
  and the light. Don't power up at once if there is a debug probe on PicoA: whether the
  camera's three signal wires (pixel clock, line, frame) still toggle tells the camera
  from PicoA.
- **Seen:**
  - 12 Dec 2026, boot `b22612ff`, about 19:20 (frame 31132): Daniel was moving the robot
    by hand; the last picture shows his hand at the camera.
  - Not seen in boot `f735872a` (12 Dec, 33 snapshots, turns and drives): the frame rose
    at every snapshot. The log note checked by replaying `b22612ff` to a test server: it
    names snapshots 57-59 and no other.

## A turn stops with "tilted too far"

- **What:** PicoB switches the motors off during a turn in place, on a flat, clear floor.
- **What the IMU shows:** not a lean (rebuilt from the stored records, pitch and roll stay
  under 2°) but shaking. Every turn in place shakes the robot; straight drives don't. The
  two stops were the strongest. Per move, the widest swing over any 0.25 s:

  | Move | Up-down acceleration | Roll rate |
  |---|---|---|
  | straight drives | 0.03-0.04 g | 1 °/s |
  | turns that ended ok (6) | 0.22-0.44 g | 11-27 °/s |
  | the two stopped turns | 0.52-0.58 g | 45-47 °/s |

  The stored records average 4 samples; PicoB's tilt filter runs on each. The cause, from
  the code, and the fix: CHANGELOG, 12 Dec, "the false tilted too far stops fixed in
  code" (the accelerometer's pull taken even while shaking, clipped at ±2 g). That fix
  wasn't enough; `tilt_tau_s` 3 s ended it (CHANGELOG, 12 Dec, "the false tilt stops
  fixed"). Note it if a turn stops again. Why turns shake at all is still open.
- **Seen:**
  - 12 Dec 2026, boot `b22612ff`: `steer r97` stopped at 37° (snapshot 12, move 11).
  - 12 Dec 2026, boot `f735872a`: `steer r180` stopped at 135° (snapshot 21, move 19).

## Small moves: odometry and the ToF short

- **What:** four 8 cm drives, odometry 32 cm, the ToF 33 cm; the camera (f 188) says about
  35 cm. Small turns moved the picture ~25 % more than odometry's angle. Long drives
  scored well (12 Dec run). The ToF reads long close up: +2 cm at 40 cm, +1 at 80 (tape).
- **Seen:**
  - 12 Dec 2026, boot `b22612ff`, snapshots 50-54 (drives) and 7-11 (turns).
  - 12 Dec 2026, boot `f735872a`: 12 turns of 30° came out 31° each by odometry (372°);
    not checked against the camera.

## The pose correction turns the heading wrong at a corner

- **What:** the PC's correction (correction off on the robot: only the page and the maps
  use it) turned the heading 5.5° and moved the pose 40 cm in two still frames. The
  camera says the robot hadn't turned (pairs 36-40 and 37-39 in `npm run score real`).
  Walked back by snapshots 61-75. Left as it is (Daniel, 13 Dec).
- **The cause:** the ToF saw an inside corner whose two walls on the map didn't meet
  (33 cm apart, the corner rule needs 30), while the pose was unsure by 20 cm. The hits
  went half to each wall, slanted 19-28° to them, and passed the gate. Details and the
  fixes tried: CHANGELOG, 13 Dec.
- **How it shows:** `npm run score real` marks a camera pair whose corrected turn is more
  than 2° off the camera's. Note it if a new drive's pairs show it, or the page's
  corrected pose jumps several degrees at a stand near a corner.
- **Seen:**
  - 12 Dec 2026, boot `5f73eb67`, frames 4672-4673 (the kitchen galley's corner, after
    snapshot 38). Smaller ones in the same boot: pairs 28-29 and 80-82 (about 2.7°),
    not looked into.

- **The WiFi went quiet** (12 Dec, boot `00eee1c8`, after a tilt stop): 10 s, then 32 s
  (the server closed the link), then it came back by itself. PicoA didn't restart. Note
  it if it happens again: where the robot stood, the signal.
