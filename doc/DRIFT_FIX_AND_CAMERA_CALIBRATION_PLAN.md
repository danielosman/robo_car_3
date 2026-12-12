# Drift fix and camera calibration — plan (12 Dec 2026)

One robot run that does two jobs at once: it tests the pose correction (the drift fix)
after the 12 Dec cleanups, and it collects the pictures and ToF frames for calibrating
the camera. One flash before it (PicoA), nothing flashed during it.

Contents: In short · For the fresh session · Rules for this run · Before the run · The
run · After the run · Open.

## In short

- **Flash PicoA once:** `build/picoA/picoA_app.uf2`, built 12 Dec from `main` (wire 8).
  PicoB stays as it is (flashed 10 Nov; its code hasn't changed since).
- **Then one run, Daniel at the robot, the agent at the CLI:** a few checks of wire 8,
  a drive that comes back to its start (the drift test), and a few stands facing a wall
  and a box (the camera data). Every move ends with a snapshot (picture, ToF frame,
  pose), as by default.
- **Truth comes from the sensors**, not from a tape measure (below).
- **After the run, offline:** score the drive, fit the camera's f and tilt. Nothing on
  the robot changes for either.

## For the fresh session

- **Read first:** this file; AGENTS.md; the README's "How we work" and "Robot tests
  after the data-flow rework"; [OUTLINE_MAP_PLAN.md](OUTLINE_MAP_PLAN.md) "In short" and
  "How the pose is checked"; [CAMERA_PARAMS.md](CAMERA_PARAMS.md) "What we take as
  true".
- **Daniel runs the server** during the run (AGENTS.md). The agent doesn't start, stop
  or restart it.
- **State on 12 Dec:** all host tests pass (`./run_tests.sh`, `npm test` in
  `pc/robot`). `npm run score`: real drives 13.3 (odometry 17.5), the simulator 36 / 22
  / 22 at turn drifts of 3 / 1 / 0.3 % (odometry 185 / 66 / 26).
- **What the cleanups of 12 Dec changed** (CHANGELOG, 12 Dec): one drift model (the
  pose check's), checking the pose in one place (`Walls.checkPose`), moving frames gated
  before they lengthen walls, wall ends that can grow unsure again, a hit on a wall stops
  a frame counting as seeing through it, one "how sure" object for walls with two kinds,
  the page draws objects by their own snapshot's correction, `/map`'s path corrected.
  The score didn't move on the real drives. OUTLINE_MAP_PLAN.md's "Left open" holds what
  is left.

## Rules for this run (Daniel, 12 Dec)

- **Truth comes from the sensors; only big, sure drift errors get fixed** (README,
  "How we work"). Here "big and sure": the PC's corrected pose clearly worse than
  odometry, by more than the ToF's own spread, and the cause found in a replay.
- **Correction off on the robot** (`robot config correct off`, the default; Daniel, 16
  Nov). The PC still computes, logs and draws its corrected pose; that is what is tested.

## Before the run

1. **Flash PicoA** with `build/picoA/picoA_app.uf2` (Daniel). No other Pico.
2. Daniel starts the server (`npm start` in `pc/robot`) and opens the page.
3. `robot status`: connected, "RAM free" about 87 KB, "ToF: 10 Hz set". The server
   refuses older firmware, so "connected" also says the flash took.
4. **Light:** room lights on, the same for the whole run (the pictures need it;
   `robot light` reads it).

## The run

A room with a flat, clear stretch of wall at least 1 m wide (the start wall), and floor
for a 1 m square in front of it. One box (any, with vertical sides, 20-40 cm high) at
hand.

### Part 1: wire 8 (README, "The outline map and the correction", item 1)

1. `robot steer g400,0` at the start: `failed`, why "the point is ... cm from the robot
   ...; a goto reaches at most 300 cm".
2. `robot steer d50`, `robot steer g-50,0`: both `ok` (the range counts from the robot).

### Part 2: the drift drive

The robot starts **facing the start wall square on, 80-100 cm from it** (ToF readings
are sharp closer than 1.2 m). A tape mark on the floor is still useful as a rough check.

1. `robot steer w2`, `robot snap`: **the start snapshot** (the wall in every column of
   rows 1-6).
2. A look round: `robot steer r30` × 12.
3. A 1 m square turning left: 4 × (`d100`, then `r30` × 4, `r-30`) (a 90° corner with
   a look past it, Daniel's rule). If the room has no space for 1 m, the largest square
   it has.
4. Back to the start: `robot steer g0,0`, then `robot steer rotate 0` (facing the start
   wall again by odometry).
5. `robot steer w2`, `robot snap`: **the end snapshot**.
6. If Daniel has time: a second loop the other way (turning right, `r-30` × 4, `r30`),
   again ending with `g0,0`, `rotate 0`, a snapshot.

What it gives: the start and end ToF frames see the same wall. Its distance (the
middle columns) and its angle across the 8 columns give how far the robot really ended
from its start, forward and in heading. Sideways along a flat wall is not seen: that
part stays a rough hand check, or a second wall at the side (a corner) gives it.

### Part 3: the camera data

Each stand: `robot steer w2`, then `robot snap`. One snapshot is a picture (160 × 120)
and a ToF frame from the same place.

1. **Facing the start wall square on, at about 60, 90 and 120 cm** (`robot steer d…`
   to move closer). Where the wall meets the floor in the picture, against the ToF's
   distance to the wall, gives the tilt.
2. **The box alone in the middle of the room, 60-90 cm ahead**, then turned so it is
   in the left part of the view (`r15`), the middle (`r-15`) and the right part
   (`r-15`). Its vertical edges, as the ToF sees them (a jump in depth between two
   columns, at a known bearing) and as the camera sees them (a pixel column), give f,
   and in the left and right parts whether the lens bends the edges (distortion).
3. **A door frame or a cupboard's edge near the side of the view** (if at hand), 1 m
   away: a straight vertical edge; bent outward in the picture means barrel distortion.

## After the run (offline, no robot)

1. **The drift test.** For each loop: odometry's end pose, the PC's corrected end pose,
   and the truth from the start and end ToF frames. Added to `npm run score`
   (`pc/robot/src/sim/score.ts`, its truth table) with where it came from. A fix only
   if the error is big and sure (the rules above); otherwise the result goes in the
   CHANGELOG and nothing changes.
2. **The camera.** A small script reads the snapshots of part 3 from a copy of the
   store (the server must not hold it): the ToF's distances and edge bearings, and the
   picture's rows and columns at the same places. It fits f (and k₁ if the edges bend)
   and the tilt. The new numbers go in `common/mounting.json`; then `npm run
   place-objects` places the saved objects again. Only if they differ clearly from f 188
   and tilt 0° (a few px, about 0.5°).
3. The CHANGELOG gets the run; this plan keeps only what is left.

## Open

- **For Daniel:** which room; whether to do the second loop; whether to run the
  README's other robot tests not yet run (the drop at a table edge, the window
  scrolling along a hallway, "Snapshots and the viewer", "Go to a point", "Camera
  features"). They need no other flash.
