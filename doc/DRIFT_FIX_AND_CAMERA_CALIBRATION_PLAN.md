# Drift fix and camera calibration — plan (12 Dec 2026)

The camera: f 188, tilt −2.0°, no lens bend. The page draws a snapshot before its map.
What is left: the false "tilted too far" stops (first), the 6° bend's cause. History:
CHANGELOG, 12 Dec.

## In short

- **Lens bend: none, f 188 stays** (the checkerboard, and the tape at 40 and 80 cm).
- **The 6° bend: one correction step.** At frames 4672-4673 the corrected heading jumps
  from −0.4° to −6.3° against odometry, then drifts back by snapshots 61-75. Why: not
  found yet.
- **Drift: no fix** (corrected end error 13.4 cm and 0.4°; odometry 17.3 cm and 5.6°).

## For the fresh session

- **Read first:** this file; AGENTS.md; the README's "How we work";
  [CAMERA_PARAMS.md](CAMERA_PARAMS.md) "What we take as true";
  [OUTLINE_MAP_PLAN.md](OUTLINE_MAP_PLAN.md) "How the pose is checked".
- **The server may be running** and hold the database. Read a copy:
  `cp pc/robot/recordings/robot2.duckdb /tmp/...` (README: one program at a time).
- **The run's data:** snapshots 1-195, pictures in
  `pc/robot/recordings/camera/202612121227/<n>.png` (160 × 120, grey). All stored poses
  are odometry (correction was off on the robot). `frame_poses` holds the PC's corrected
  poses from a replay (`robot walls 195`).

## Left

1. **First: the false "tilted too far" stops in turns** (agreed, Daniel, 12 Dec; PicoB).
   Twice a turn in place stopped with "tilted too far" on a flat floor (doc/WATCH_LIST.md:
   the IMU data, both boots, move numbers). The robot didn't lean (under 2°); it shook.
   - **Why** (from the code, `picoB/app/odometry.c` `update_tilt`, every sample at 416 Hz):
     the tilt is the gyro's rate added up, pulled toward gravity's direction from the
     accelerometer, `atan2(ay, az)` and `atan2(ax, az)`, with no check that the robot is
     still. The accelerometer is set to ±2 g (`drivers/imu.c`), so a strong shake clips;
     when the up-down reading swings near or below zero, a small sideways offset becomes
     an angle near ±90-180°, always the same way. Many such samples add up to 15°, and
     `drive.c:87` switches the motors off at once. The stored records average 4 samples,
     so they look calm (through the same filter: under 2°); only the raw samples do it.
   - **Fix 1:** use the accelerometer's pull only when its length is near 1 g (0.85-1.15 g);
     otherwise the gyro alone for that sample.
   - **Fix 2:** the tilt fault only when over 15° for 0.3 s (a lift or a fall lasts longer;
     a shake doesn't).
   - **Steps:** host tests first (`picoB/test_odometry.c`, `picoB/test_drive.c`: a shaking signal with a small
     sideways offset, clipped at 2 g, must not reach 15°; a real 20° lean held 0.3 s must
     stop); `./run_tests.sh`, `tools/lint.sh`, build; flash **PicoB**
     (`build/picoB/picoB_app.uf2`). Robot test: `steer r180` and `r-180` a few times, each
     ok; lift the robot during a long turn: it stops within about half a second.
   - **Not in this step:** why turns in place shake at all (straight drives don't): later,
     if it matters.
2. **The 6° bend's cause.** Replay boot `5f73eb67` up to snapshot 39 and look at what
   the correction matched at frames 4672-4673 (the rotate after snapshot 38): which
   walls, how sure. A fix only if the cause is found and the error is big and sure.
   A lead: small turns moved the picture ~25 % more than odometry's angle (doc/WATCH_LIST.md).
3. **Furniture as shapes: the camera's objects** (decided, Daniel; long term). See
   below. The outline map gets no rule for thin legs.

## The page's map after a server start

- The server builds the newest boot's outline map in the background when it starts
  (~35 s for boot `5f73eb67`); the page shows the snapshot at once and the map when ready.
  Another boot's first map still takes that long.
- **If still too slow:** profile the mapper (~5 ms a frame is a lot for 64 zones), and
  don't keep an outline for every snapshot, only those the page asks for.

## The long-term goal: objects from the camera are obstacles (Daniel, 12 Dec)

- **Why:** thin chair and table legs and irregular furniture (the clothes rack) make
  the cell map go wrong over time. The ToF alone can't be the only source of obstacles.
- **The idea:** camera object detection (`robot detect`) places each object on the map
  as a rectangle, as well as it can. **The rectangle is an obstacle**, like a blocked
  cell: moves, gotos and `robot check` stop before it.
- **The whole outline counts.** The robot doesn't drive under a chair or a table, or
  close to the clothes rack, even where it would fit between the legs. Small enough is
  not worth the risk.
- **Good calibration first:** a rectangle is only as good as f, the tilt and the lens
  bend that place it (all three done: f 188, tilt −2.0°, no bend).
