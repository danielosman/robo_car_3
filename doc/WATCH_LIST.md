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

## A turn stops with "tilted too far"

- **What:** PicoB switches the motors off during a turn in place, on a flat, clear floor.
- **Seen:**
  - 12 Dec 2026, boot `b22612ff`: `steer r97` stopped at 37° (snapshot 12).

## Small moves: odometry and the ToF short

- **What:** four 8 cm drives, odometry 32 cm, the ToF 33 cm; the camera (f 188) says about
  35 cm. Small turns moved the picture ~25 % more than odometry's angle. Long drives
  scored well (12 Dec run). The ToF reads long close up: +2 cm at 40 cm, +1 at 80 (tape).
- **Seen:**
  - 12 Dec 2026, boot `b22612ff`, snapshots 50-54 (drives) and 7-11 (turns).
