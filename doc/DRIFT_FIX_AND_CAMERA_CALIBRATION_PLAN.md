# Drift fix and camera calibration — plan (12 Dec 2026)

The run (boot `5f73eb67`) is scored, the page pans by keys and draws a snapshot before its
map, the camera's tilt is fitted (−2.0°). What is left: wire 8's checks on the robot
(first), the lens bend (a checkerboard), the 6° bend's cause. History: CHANGELOG, 12 Dec.

## In short

- **Lens bend: a checkerboard next (Daniel).** The turns give a barrel bend, k₁ ≈ −0.18 ± 0.04. The
  placement code has none, so near the left and right edges a bearing is off by ~2°.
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

1. **First, at the start of the next run: wire 8's checks** (PicoA has wire 8 since the
   12 Dec flash; no flash needed). A few minutes, README "The outline map and the
   correction", step 1:
   - near the start, `robot steer g400,0` is refused, and the answer says why: the point
     is ... cm from the robot, a goto reaches at most 300 cm;
   - after driving 2 m along x, `robot steer g400,0` drives (the range counts from where
     the robot is now).
2. **The lens bend: a checkerboard before the next run (Daniel, 12 Dec).** Then, if it
   confirms k₁ ≈ −0.18 (f ≈ 194 at the centre), the bend goes in `place.ts` and
   `mounting.json` (a new field the firmware's build also reads). The checkerboard: 15-20 pictures (`robot snap`) of a flat A4 board, about 7 × 5
     squares of 3-4 cm, held 30-60 cm away, in the middle, corners and edges of the view.
     It gives f, k₁ and the picture's centre together. Not the tilt: that needs the
     robot on the floor and is fitted already.
3. **The 6° bend's cause.** Replay boot `5f73eb67` up to snapshot 39 and look at what
   the correction matched at frames 4672-4673 (the rotate after snapshot 38): which
   walls, how sure. A fix only if the cause is found and the error is big and sure.
4. **Furniture as shapes: the camera's objects** (decided, Daniel; long term). See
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
  bend that place it (tilt done; the lens bend is item 2).
