# Drift fix and camera calibration — plan (12 Dec 2026)

The camera: f 188, tilt −2.0°, no lens bend. The page draws a snapshot before its map.
What is left: furniture as shapes. The 6° bend is left as it is (doc/WATCH_LIST.md).
History: CHANGELOG, 12 and 13 Dec.

## In short

- **Lens bend: none, f 188 stays** (the checkerboard, and the tape at 40 and 80 cm).
- **The 6° bend: a corner matched wrong.** At frames 4672-4673, the first still check
  after a turn with no frames, the ToF saw an inside corner. Its hits went half to each
  of two walls that didn't meet, slanted 19-28° to them. The check turned the pose 5.5°
  and moved it 40 cm. The camera says the heading barely changed (≤ 1.2°). Left as it is
  for now (Daniel, 13 Dec): on doc/WATCH_LIST.md.
- **The score checks the heading by the camera:** `npm run score real` also prints the
  camera pairs (two snapshots at one place; the pictures' shift is the true turn). Now:
  real end points 27.2, pairs 22.1° (odometry 3.3°), simulator 35.8, 22.5, 21.9.
- **Drift: no fix** (corrected end error 13.4 cm and 0.4°; odometry 17.3 cm and 5.6°).

## For the fresh session

- **The robot runs link version 8**; PicoB's tilt filter `tilt_tau_s` is 3 s (the false
  tilt stops fixed, CHANGELOG 12 Dec). Not in the plan: why turns in place shake at all.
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

1. **Furniture as shapes: the camera's objects** (decided, Daniel; long term). See
   below and [OBJECTS_PLAN.md](OBJECTS_PLAN.md) (detection and placing are built).
   The outline map gets no rule for thin legs. First: agree the steps with Daniel.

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
