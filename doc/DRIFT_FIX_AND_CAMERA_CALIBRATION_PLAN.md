# Drift fix and camera calibration — plan (12 Dec 2026)

The run is done (boot `5f73eb67`, 12 Dec, CHANGELOG). What is left: one fix on the page
(panning), then offline work on the run's data: score the drift, fit the camera, and two
leads on the maps. No robot needed. Nothing has been flashed since the run.

Contents: In short · For the fresh session · The run's data · What we know now · Left ·
The long-term goal.

## In short

- **First: the page's panning.** A right-button drag opens the context menu and the pan
  never ends; the next left click then steers the robot (a goto). No mouse panning;
  pan with the arrow keys (Left below, item 1).
- **Drift correction: good enough, no fix.** At the end the PC's corrected pose was off
  by 13 cm and 0.4°; odometry was off by 17 cm and 5.6°. Neither error is "big and sure"
  (README, "How we work").
- **Outline map: good enough for walls, not for furniture.** It finds the room's walls,
  the 45° ones too. Tables and chairs (legs, tops above 23 cm) end up as scattered
  points, not shapes.
- **Camera: the data is there.** Daniel's box (24 × 16 × 14 cm) seen whole in 4
  snapshots gives f and the tilt. Wall stands and turns of known angle check it.
- **The room:** `doc/room_outline_12dec.svg`, drawn by hand from the ToF points and
  odometry poses. Every shape carries its map cm and how sure it is.

## For the fresh session

- **Read first:** this file; AGENTS.md; the README's "How we work";
  [CAMERA_PARAMS.md](CAMERA_PARAMS.md) "What we take as true";
  [OUTLINE_MAP_PLAN.md](OUTLINE_MAP_PLAN.md) "How the pose is checked".
- **The server may be running** and hold the database. Read a copy:
  `cp pc/robot/recordings/robot2.duckdb /tmp/...` (README: one program at a time).
- **No robot, no flash.** `robot` commands that read a snapshot (`robot tof n`,
  `robot camera n`, `robot features n`, `robot walls n`) work while the server runs.

## The run's data

- **Boot `5f73eb67`**, snapshots 1-195, pictures in
  `pc/robot/recordings/camera/202612121227/<n>.png` (160 × 120, grey).
- **In the store:** `snapshots` (pose, ToF pose, lux, image), `snapshot_zones` (the
  8 × 8 ToF frame), `snapshot_features` (192 snapshots, 13 391 features), `frames` and
  `zones` (6 797 ToF frames, 813 still), `moves` (145 rotates of at most 30°, 45 drives of
  at most 50 cm, 18.8 m in all), `imu`.
- **Correction was off on the robot** (`correct off`): all stored poses are odometry. The
  PC's corrected poses come from a replay (`robot walls n` writes `frame_poses` for the
  boot up to snapshot n).
- **Light:** 3-69 lux. It was dark in the kitchen (snapshots 41-90); its pictures are
  noisy.

Snapshots that matter:

| Snapshots | What | For |
|---|---|---|
| 1 | start, pose 0, 0, 0°; table and chairs about 1.8 m ahead | drift truth |
| 2-13 | look round at the start, 12 × r30 | f (turns), outline |
| 25, 27, 29 | facing a bookshelf + wall square on, at about 120, 90, 60 cm (w2 before each) | tilt |
| 43, 55 | kitchen end wall square on, about 80 cm | tilt (check) |
| 44-55 | look round in the kitchen, 12 × r30 | f (turns) |
| 60, 66 | the end of a white kitchen unit, 60 cm: a vertical edge with a depth jump | f |
| 2, 105, 132, 172 | Daniel's box (24 × 16 × 14 cm) on the floor, clear, at about 130, 69, 106, 124 cm | f and tilt (the main source) |
| 13, 90, 91, 96, 97, 104, 150, 171, 192, 193 | the same box near the side of the view or far | distortion (k₁), check |
| 18 | a table leg and a ladder, 40 cm ahead | f |
| 187-188, 193-194 | small turns: r11, r-12 | f (turns) |
| 195 | end, odometry pose −1, 0, −1° (w2 before it) | drift truth |

## What we know now

### The drift test

Truth at the end, from Daniel's tape for x and y and from the camera for the heading
(start and end pictures shifted 15 px, ≈ 4.6° at f 188; Daniel: "about 5° to the
left"):

| End pose | x (cm) | y (cm) | heading | error |
|---|---|---|---|---|
| Truth | −7 | −16 | +5° | — |
| Odometry | −0.7 | +0.1 | −0.6° | 17.3 cm, 5.6° |
| PC corrected (replay, `frame_poses`, frame 14668) | −5.7 | −29.4 | +5.4° | 13.5 cm, 0.4° |

- The PC finds the heading and the forward part. It puts the robot 13 cm too far right.
- The corrected pose is 6.8 cm and 1.9° unsure by its own measure (`xy_sd`, `yaw_sd`),
  so 13 cm sideways is about 2 sd. Not big and sure: no fix.
- The x and y truth is a hand measurement, a rough check (README). The ToF can't give
  the sideways part here: the start view isn't a flat wall (table and chairs).
- About 4 000° of turning in all; 5.6° of heading error is about 0.13 %.

### The outline map

- Its walls (`robot walls 195`, 57 walls) match the hand drawing: the right wall (304 cm),
  the balcony bay at 45° (283 cm), both kitchen galley walls, the back wall.
- **Lead:** in the PC's corrected frame the right wall and the back wall meet at about
  83°. In the odometry cloud they meet at 89°. If the room is square there, the correction
  bent the map by about 6° somewhere mid-run. It reached 24.8 cm at snapshot 82 (the
  kitchen). Worth a replay before anything else is trusted mid-run.
- **Gap:** tables, chairs and the clothes rack are thin legs below 23 cm and tops above
  it. The cell map shows them as a few scattered cells, and the outline makes no shape of
  them. The hand drawing needed the camera to name them and draw their rectangles.
- **ToF readings of 30-40 cm in rows 1-4**, in many still frames near the dining chairs
  and the clothes rack. They aren't ghosts: no zone held a steady 25-45 cm through a
  drive (2 zones in 1 drive out of 45). Most are chair rungs and table crossbars about
  18 cm up. They made the robot stop before obstacles six times near the table.

### The camera

- **Daniel's box: 24 cm long, 16 cm wide, 14 cm high** (Daniel), on the floor near
  (111, 67) by odometry, seen whole in 2, 105, 132, 172. It is the best source for
  both numbers:
  - its picture corners (four on the floor, four 14 cm up) and its known size give f
    and the tilt at once: the floor corners' rows against their distance give the
    tilt; the width in pixels against the distance gives f;
  - the camera is 10.8 cm up and the box is 14 cm high, so its top edge sits just above
    the horizon row and its foot below it. The two rows' gap fixes f, their middle
    fixes the tilt, with no distance needed;
  - the box's distance comes from the ToF in the same snapshot (rows 4-5 hit it from
    about 1.3 m in). Don't use the map's box position: the odometry poses drift
    ±10 cm across the run;
  - the box is often turned against the view (two faces show). Fit its place and turn
    on the floor with f and tilt (a small least-squares fit over the 4 pictures).
- **Tilt, from walls:** snapshots 25, 27, 29. The wall's foot (skirting on the right, the bookshelf's
  foot on the left) is a clear row in each picture, and the ToF gives the distance. The
  bookshelf front and the wall are a few cm apart: use the columns of one surface. 43 and
  55 are a check.
- **f, from turns:** pictures 30° apart overlap by about 16° (the view is about 46°).
  The pixel shift of the same thing, against the IMU's turn, gives f. The small turns
  (r11, r-12) overlap almost fully. Then the shift across columns shows any distortion
  (k₁). The IMU's turn is good to about 0.13 % (above).
- **f, from edges:** a vertical edge with a depth jump in the ToF (snapshots 18, 60, 66)
  against its pixel column. A check on the turns.
- **Enough for both.** Three sources that check each other: the box, the walls, the
  turns. A fresh agent with the pictures and the store has all it needs.

## Left

1. **The page: pan with the arrow keys, no mouse panning** (Daniel, 12 Dec).
   - **Now** (`pc/robot/public/app.js`, "Panning by dragging"): `pointerdown` starts a
     drag on any button and nothing stops the context menu. With the right button the
     menu takes the `pointerup`, so the drag never ends; the next left click ends it and
     counts as a click: it steers (a goto) or picks a snapshot.
   - **Fix (Daniel):** no mouse panning at all, so a click is only ever a click. No
     button starts a drag: left, right and middle. The canvas blocks the
     context menu (`contextmenu`: `preventDefault`), so a stray right click does
     nothing. A left click steers or picks a snapshot as now, and the wheel still
     zooms.
   - **The arrow keys pan the map**, a fixed share of the view per press (e.g. 1/10 of
     its width). They follow the page's map frame (↑ shows more of +x, → more of −y)
     and turn off "follow" as a drag did. They are ignored while typing in a box (the
     same handler and rule as Space-to-stop).
   - Shown in the page's help (the key list beside Space) and the README's page section.
     A host test if `app.js` has one for keys; else a check by hand on the page (no robot
     needed: a test server, README).
2. **Score the drive.** Add the end truth (snapshot 195: x −7, y −16, yaw +5°, Daniel's
   tape and the camera) to `TRUTH` in `pc/robot/src/sim/score.ts`, with where it came
   from. Run `npm run score`; record the result in the CHANGELOG.
3. **Fit the camera** (CAMERA_PARAMS.md). A small script on a copy of the store:
   - f and the tilt from the box (2, 105, 132, 172; 24 × 16 × 14 cm), the main fit;
   - the tilt from 25, 27, 29 (the wall's foot row against the ToF distance), a check;
   - f and k₁ from the turns (2-13, 44-55, 187-188, 193-194), checked on 18, 60, 66.
   The three must agree to a few px and about 0.5°; if not, say why before changing anything.
   New numbers go in `common/mounting.json`, then `npm run place-objects`. Only if they
   differ clearly from f 188 and tilt 0° (a few px, about 0.5°).
4. **The 6° bend (lead).** Replay boot `5f73eb67` (`npm run fakerobot -- 5f73eb67`, a
   test server) and look at where the corrected heading departs from odometry
   (snapshots 40-95, the kitchen). A fix only if the cause is found and the error is
   big and sure.
5. **Furniture as shapes: the camera's objects (decided, Daniel; long term, after
   item 3).** See "The long-term goal" below. The outline map gets no rule for thin
   legs.
6. Then the CHANGELOG gets the results, and this plan keeps only what is still left.

## The long-term goal: objects from the camera are obstacles (Daniel, 12 Dec)

- **Why:** thin chair and table legs and irregular furniture (the clothes rack) make
  the cell map go wrong over time. The ToF alone can't be the only source of obstacles.
- **The idea:** camera object detection (`robot detect`) places each object on the map
  as a rectangle, as well as it can. **The rectangle is an obstacle**, like a blocked
  cell: moves, gotos and `robot check` stop before it.
- **The whole outline counts.** The robot doesn't drive under a chair or a table, or
  close to the clothes rack, even where it would fit between the legs. Small enough is
  not worth the risk.
- **First comes good camera calibration** (item 3): a rectangle is only as good as f,
  the tilt and the lens bend that place it.
