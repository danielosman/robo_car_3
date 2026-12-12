# Drift fix and camera calibration — plan (12 Dec 2026)

The camera: f 188, tilt −2.0°, no lens bend. The page draws a snapshot before its map.
What is left: the false tilt stops (first), then the 6° bend's cause.
History: CHANGELOG, 12 Dec.

## In short

- **Lens bend: none, f 188 stays** (the checkerboard, and the tape at 40 and 80 cm).
- **The 6° bend: one correction step.** At frames 4672-4673 the corrected heading jumps
  from −0.4° to −6.3° against odometry, then drifts back by snapshots 61-75. Why: not
  found yet.
- **Drift: no fix** (corrected end error 13.4 cm and 0.4°; odometry 17.3 cm and 5.6°).

## For the fresh session

- **The robot runs link version 8** (flashed 12 Dec, boot `00eee1c8`): `robot picob
  report`, `get` and `set` work.
- **Read first:** this file; AGENTS.md; the README's "How we work";
  [COMMUNICATION_PLAN.md](COMMUNICATION_PLAN.md);
  [CAMERA_PARAMS.md](CAMERA_PARAMS.md) "What we take as true";
  [OUTLINE_MAP_PLAN.md](OUTLINE_MAP_PLAN.md) "How the pose is checked".
- **The server may be running** and hold the database. Read a copy:
  `cp pc/robot/recordings/robot2.duckdb /tmp/...` (README: one program at a time).
- **The run's data:** snapshots 1-195, pictures in
  `pc/robot/recordings/camera/202612121227/<n>.png` (160 × 120, grey). All stored poses
  are odometry (correction was off on the robot). `frame_poses` holds the PC's corrected
  poses from a replay (`robot walls 195`).

## Left

1. **The false "tilted too far" stops in turns** (PicoB). The two fixes (gravity
   only from samples near 1 g; the stop only after 15° for 0.3 s) did not stop them: 2
   of 4 turns on 12 Dec (boot `db0fb7f6`, both `r180`), though the stored records rebuild
   to under 2°. So what trips it is in the raw samples, which the records average.
   - **Now possible without a flash** ([COMMUNICATION_PLAN.md](COMMUNICATION_PLAN.md)):
     every tilt stop sends the tilt watch (samples, those outside the gravity band, those
     clipped, the accelerometer's length, the largest pitch and roll);
     `robot picob report` gives the same after a turn that ended ok; `robot picob set`
     changes the tilt's numbers (`tilt_max_deg`, `tilt_time_s`, `tilt_tau_s`,
     `gravity_min_g`, `gravity_max_g`).
   - **Seen 12 Dec:** a `steer r30` that ended ok had 220 of 4819 samples outside the
     gravity band, length 0.54-2.72 g, roll up to 12.4°.
   - **Test:** a few `steer r180` and `r-180`, `robot picob report` after each; compare
     a stopped turn's watch with an ok one's. Lift the robot during a long turn: it
     stops within about half a second.
   - **If the watch can't explain it:** the raw IMU samples (COMMUNICATION_PLAN.md, left
     out until needed).
   - **Not in this step:** why turns in place shake at all.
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
