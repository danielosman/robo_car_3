# Placing camera objects on the map — plan (13 Dec 2026)

Written so a fresh agent can build it from this file alone. **The MVP is agreed (Daniel,
13 Dec). M1-M4 are done (CHANGELOG, 13 Dec): built, and judged by Daniel on the page.
M5-M8 (the fixes from his look) are built. Next: "The problems now", "The goal at snapshot 195" and "Next steps" 1-6, waiting for his yes.** The rest of the design
comes after it, each part only when its turn comes. The research behind it is in the
CHANGELOG (13 Dec, "research log"); "How an expert would approach this" is a second opinion, not
instructions (see its note).

## What and why

- **What:** every object the camera finds becomes **one rectangle on the map, once**:
  not one rectangle per sighting, as now.
- **The rectangle covers the whole object.** A chair is one rectangle around all its
  legs and its base, not four legs. A table is one rectangle around its legs and top. The
  clothes rack is one rectangle.
- **Why:** later the rectangles become obstacles. The ToF sees chairs, tables and the
  clothes rack only as a few scattered legs, so the cell map lets the robot drive between
  them and under the seat. One rectangle per object fixes that. An obstacle in the wrong
  place, or five copies of one chair, is worse than none.
- **The main case is the chair-like object:** legs, a base or a frame, and little for the
  ToF to see. Its rectangle comes from the camera: its direction from the box's edges in
  several pictures, its distance from where the box meets the floor.
- **Not in this plan:** using the rectangles as obstacles (moves, gotos, `robot check`).
  That comes after this works.

## For the fresh worker

- **Read first:** this file; AGENTS.md; README "How we work" and "Conventions";
  doc/OBJECTS_PLAN.md "What robot detect does" and "The camera geometry";
  doc/CAMERA_PARAMS.md "What we take as true"; the code in `pc/robot/src/objects/` with
  its tests; `pc/robot/src/correction.ts`; `pc/robot/vlm_lab/README.md` (the scripts the
  tests below were made with).
- **Rules (README):** read the code a step changes; tests first where they make sense
  (`npm test`, `npm run lint`, `npm run typecheck` in `pc/robot` stay green); a fresh
  reviewer after each step (AGENTS.md "Code review"); after a step, the CHANGELOG (what
  happened), ARCHITECTURE.md, README (how to use it), and this file (only what is now and
  what is left). **Commit only when Daniel asks.**
- **How every step ends (the MVP's M1-M4 and every step after them). The next step
  starts only when all of these are done:**
  1. **Tests:** written first where they make sense; `npm test`, `npm run lint` and
     `npm run typecheck` in `pc/robot` green.
  2. **Checked on real data:** the step's "done when" run on boot `5f73eb67` on the test
     server, and its result written in the CHANGELOG (numbers, and what looked wrong);
     `robot objects 195` saved as `objects_<step>.json` and compared with the step
     before (see "Decided").
  3. **Reviewed:** a fresh reviewer subagent (AGENTS.md "Code review": it reads Daniel's
     guide itself and only reports). The main session fixes what it finds, runs 1 and 2
     again, and asks a fresh reviewer again if the fixes were large.
  4. **The docs** updated as in "Rules" above.
  - **A check that fails:** fix it within the step. If it can't be fixed, or the fix
    would change the plan, stop and ask Daniel; don't go on to the next step.
  - **Daniel says yes to each of the next steps 1-6** before it is built.
- **No robot needed.** Everything runs on stored snapshots. Use a test server on a copy
  of the database (README "The page without the robot"; `pc/robot/vlm_lab/README.md`
  "Set-up"). Never start, stop or write to Daniel's own server or database.
- **The test data, ready:** `pc/robot/recordings/object_mvp_13dec/` (not in git): a
  copy of the database with only boot `5f73eb67`, every snapshot detected (prompt 7,
  thinking off), its pictures, and `objects_195.json` (`robot objects 195` at M4, to
  compare with). Copy the folder (never use it in place), then in `pc/robot/`:
  `RECORDINGS=<the copy> ROBOT_PORT=4311 PORT=8091 ANNOUNCE_TO=127.0.0.1 npm start`.
  No `detect_all` needed. The first `robot objects` of the boot takes ~35 s.
- **The model:** llama.cpp on http://127.0.0.1:8080 (Daniel starts it), `MODEL`
  `gemma-4-31b` (pc/robot/.env), thinking off, temperature 0.
- **Simple first** (DATA_FLOW_PLAN.md): a rare case returns an error, is counted or is
  ignored.

## Decided (Daniel, 13 Dec)

- One rectangle per real object, covering all its parts; chair-like objects are the
  first priority, not later.
- Objects are placed by the PC's corrected pose (the outline maps' correction).
- Different objects may overlap on the map (a chair pushed under a table); the model is
  told so.
- How a step is judged: Daniel looks at the objects on the page; Claude looks at the
  snapshots and the model's answers, helped by the numbers in "How a step is judged".
  Not against `doc/room_outline_12dec.svg` (wrong in some details).
- The expert section is an alternative view only.
- The MVP first (M1-M3); Daniel judged it on the page (M4).
- After M4 (Daniel, 13 Dec): "good for an MVP". The worst errors are false objects and
  rectangles over free floor: as obstacles they would close floor the robot can drive.
  Fix those first (M5-M8).
- After M8 (Daniel, 13 Dec): no rectangle where the ToF sees only free floor. An object
  is removed by the ToF, not by the model: when all its cells are free, and all were
  seen recently and well (a chair's thin legs are easy to miss: missing them must not
  remove the chair). "Same object or not" from several views is the model's job. An
  object may be 2-3 rectangles (the L-shaped sofa). A rectangle moves or turns only if
  that fits the ToF's cells better. Choices of meaning (which turn, same object, may two
  things overlap) are the model's, from options code draws; no fixed rules for them.
  Objects don't become obstacles until Daniel is sure they are placed right.
- Only `sure` objects will become obstacles (when obstacles come; not in this plan).
- Objects are kept to compare results between changes (Daniel, 13 Dec): each step saves
  `robot objects 195` of the test data as `objects_<step>.json` (e.g. `objects_m5.json`)
  beside `objects_195.json` (M4) in `pc/robot/recordings/object_mvp_13dec/`, and its
  CHANGELOG entry says what changed against the step before. Not in the database: the
  objects stay worked out on read.

## Words

- **Sighting:** one box in one snapshot's detect run (a `detections` row).
- **Object:** one real thing. It has one or more sightings (its links).
- **Stand:** where the robot stood for a snapshot. Snapshots within 10 cm and 10° of each
  other are one stand: their pose errors are the same, so they count as one view.
- **Edge rays:** the directions from the camera through a box's left and right edges.
- **The map frame:** the corrected pose's frame, as the page and the cell map use.

## The rules that run through everything

- **Code measures, the model judges.** Code works out directions, distances, sizes,
  places. The model answers: is it a real object (and what is it), is it the same as one
  we know.
- **The model never gives numbers for places or boxes** (no "move it 12 cm", no new box).
  Tested 13 Dec: it named what was wrong with a box but rarely fixed it, and its fixes
  were as often worse; it misread the cell map.
- **The model compares pictures.** Same object or not: 8 of 9 right in the tests.
- **Directions are good, distances are not.** The box's left and right edges give the
  direction; its bottom edge gives the distance only roughly (1 px is 5 cm at 1 m, 20 cm
  at 2 m). So an object's place comes from its sightings' directions together, with the
  distances as loose help.
- **Observations are stored, places are worked out.** Stored: boxes, the model's answers,
  links. Worked out on read: every place on the map, from the stored rows and the
  corrections of now. A new pose correction or calibration moves every object without
  asking the model.
- **Pictures go to the model enlarged 4.8× (768 × 576) by nearest neighbour,** overlays
  drawn after enlarging, 4 px wide. llama.cpp then passes them through unchanged (192
  image tokens; the raw picture gets 80). Detection on enlarged pictures halved the
  distance error against the ToF and found two missed objects.

## How it works now (the MVP's M1-M3, 13 Dec)

- `robot detect n` (`objects/api.ts`, `session.ts`): the picture to the model, enlarged
  4.8× for Gemma (prompt version 7); boxes `[ymin, xmin, ymax, xmax]` on 0-1000
  (`labels.ts`), saved in `detect_runs` and `detections` (`objects/db.ts`, schema in
  `store.ts`). A new run replaces the snapshot's old one. `robot detect_all [--from=n]`:
  every snapshot of the newest boot without a run, thinking off.
- **Objects are worked out on read** (`db.ts` `objectsAt`, `objects/link.ts`
  `objectsOf`): the boot's boxes up to a snapshot, each pose raw odometry corrected by the
  outline map's correction then; each box joins the object it fits (the gate) or starts a
  new one; one rectangle per object, as wide as its boxes and as deep (M6). Nothing about objects is
  stored. ARCHITECTURE.md, `objects/`, says how.
- `robot objects [n]` and the page (`/api/snapshots/<boot>/<n>/objects`) show them; the
  page draws them as they come.
- **At M4** (the test data, snapshot 195): 30 objects, 131 of 240 boxes with several
  objects in their gate (CHANGELOG, 13 Dec); 33 objects after M6.

## The first version (MVP)

**Agreed by Daniel (13 Dec).** It gives the main
value (one rectangle per real chair-like object, not five copies) with code only: no
model call besides detect, nothing new stored. Build this first; the full design below
comes after it, step by step.

### What the MVP does (built: M1-M3)

- Detect runs on every snapshot of a boot, on the enlarged picture.
- Objects are **worked out on read**, from the stored boxes, in snapshot order: each box
  joins the known object it fits (the gate) or starts a new one. Nothing about objects is
  stored: change the code, and every object changes with it.
- Each object is one rectangle: a fused point from all its boxes, sized by them (M6).
- The page and `robot objects` show the objects.

### M1-M4: done (13 Dec)

- Built as "How it works now" says, then judged by Daniel; what was found is in the
  CHANGELOG. The MVP's numbers (the gate, the doubts, stands, sure) are in `link.ts`.

## Fixes from M4 (M5-M8, agreed 13 Dec)

Each step ends as "How every step ends" says. All in `objects/` (`link.ts` unless said),
worked out on read as now; nothing new stored. Check each on the test data with `robot
objects 195`, the page, and, from `pc/robot/`, `BOOT=5f73eb67 ROBOT_API=http://127.0.0.1:8091
node vlm_lab/free.ts 195` (free floor under each rectangle), against `objects_195.json`.

### M5: the box's size, shown — done (CHANGELOG, 13 Dec)

- `place.ts` `place()` gives each box its `size` (`ok`, `too_small`, `too_big`,
  `unknown`) and width; shown in `robot detect`, `robot objects` and the page (grey).
  The model can use it (next steps 3-4, the check).

### M6: depth from what was seen — done (CHANGELOG, 13 Dec)

- `link.ts` `sizeOf`: depth = the rectangle's width within the label's depth range; the
  gate uses it. `place()` gives only the front edge (`cx`, `cy` its middle).

### M7: solid things sit on the ToF's hits — done (CHANGELOG, 13 Dec)

- `link.ts` `snapOf` moves a solid object along its view onto the cell map's blocked
  cells at snapshot n (`objectsOf`'s `world.blocked`: `maps/cell_map.ts` `blockedIn`,
  `at(x, y)` and `near(x, y, r)`); the gate keeps the unmoved point. `robot objects`
  says `tof`.

### M8: misses, counted and shown — built; removal by them dropped (Daniel, 13 Dec)

- `link.ts` `missesOf` counts each object's missed stands (in all, and since its last
  sighting) from the snapshots detect ran on (`world.looks`, `db.ts` `looksUpTo`); the
  line of sight ends 0.2 m short of the front, moved or not. `robot objects`: `missed`,
  `missed_since_seen`, `last_seen`; the page: "missed 3×". Nothing is removed.
- Daniel: objects are removed by the ToF, not by detect's misses ("Next steps" 6).

## The problems now (after M8, Daniel's look, 13 Dec)

Seen on the test data at snapshot 195 (`objects_m8.json`, 33 objects; CHANGELOG, 13 Dec),
checked by a fresh reviewer against the code:

1. **Rectangles on free floor.** A rectangle is placed from the camera alone, even where
   the ToF has seen only free floor. Worst case: the "shelf" at 195 (object 30), really
   the dining table the robot stands under, on 100 % free floor. Two causes: its box is
   cut at the top (the table reaches over the camera), so its bottom edge is the far
   legs, and the code makes that the rectangle's front: it lies 45 cm behind the far
   legs; and a far "cabinet" box at 131 (1.7 m) joined it through the wide gate, which
   alone makes it "sure".
2. **The gate is wide for far boxes.** Its distance doubt grows as d² (`link.ts`), so a
   far box joins almost anything in its direction (object 30; at M4, 131 of 240 boxes
   had several objects in their gate).
3. **Slivers.** 8 of 33 objects are 5-12 cm "objects" (14, 19-21, 23, 29, 31, 32): leg
   boxes. "object" allows widths from 5 cm, so M5 calls them `ok`. Every "table" is
   60 × 60 cm: leg and chair boxes widened to the table's smallest size.
4. **No way to remove an object.** M8 counts "misses" (the camera looked at the spot and
   detect drew no box): too few to use, and wrong in principle: detect fails often
   (185-186: the plant is there, dark against the window). Daniel: remove by the ToF.
5. **The dining table is ~11 rectangles** (objects 1, 10, 12-15, 17, 21-23, 30): the
   chairs round it called "table", a box per leg (3), thin things kept apart by the gate
   since M6, placed from under the table (1). The truth: 1 table, 4 chairs (Daniel).
6. **One object seen in parts.** Boxes cut at a side, or partial views from different
   places, start new objects (the cabinet at 178-179; the cardboard box is two objects
   ~26 cm apart). "Same object" is the model's job, with several views.
7. **Rectangles don't fit the ToF's cells.** The direction comes from the mean view only,
   never turned to fit the cells. M7 moves a solid thing along the view on as few as 2
   cells, even when that leaves more free floor under it (sofa 2: 18 cm, free 21 → 33 %),
   and never sideways (the first cardboard box stays 10-15 cm off).
8. **Chairs and tables are mostly free floor to the ToF** (75-94 % under them; thin legs
   are often not marked blocked: 77). A rule of "occupied cells needed" would hide them.
9. **Shapes that aren't one rectangle.** The L-shaped sofa is two rectangles that overlap
   and don't meet.
10. **We don't know when a cell was last seen.** A cell keeps its best measurement, and
   changes for a better one or for 3 good ones in a row (q ≥ 0.3, `picoA/app/cell_map.c`);
   no time. Outside the 6 × 6 m window the tiles keep only the column, no confidence, and
   the objects span ~5.8 × 5.4 m.

## The goal at snapshot 195 (Daniel, 13 Dec)

What the test data should give, one object each, each in the right place, size and
turn: the dining table with its 4 chairs under it, two on each side (5 objects); the
cardboard box; the office chair; the pouf; the plant pot; the L-shaped sofa (one object
of 2 rectangles); the rest of the room's furniture once each. No rectangle on floor the
ToF has seen free. Every step below reports how far it gets towards this, against the
step before (`objects_<step>.json`, `free.ts 195`, the page).

## Next steps (proposed 13 Dec, for Daniel's yes)

The split stays as the rules say: **code measures and offers choices, the model
chooses.** Code works out places, sizes, turns and what the ToF saw, and draws a few
options; the model looks at the pictures and picks one, or says same / not same. No
fixed rules about what fits under what: the model decides those, case by case. The model
never types a number.

1. **Clean boxes before linking** (problems 1-3; code, small). Measurements only: a box
   too narrow to be its whole object (a leg, under 15 cm) joins an object but never
   starts one; a box further than 2.5 m never links (its distance is too rough); a near
   box cut at the top (the robot under a table) has its bottom edge at the far side, not
   the front. Target: 33 objects → ~24; object 30 gone from the free floor.
2. **Options from code, checked by the ToF** (problems 1, 7, 8). For each object code
   makes a few candidate rectangles that fit its boxes' edge rays: turned (e.g. 0°, 45°,
   90° to the view, and the walls' directions), moved along the view, sized within the
   label's real size. Each is scored by the ToF: occupied cells it covers, free cells it
   covers. Candidates on mostly free floor are dropped, unless the object is see-through
   (legs) and nothing better exists. Replaces M7's snap.
3. **The model picks the option** (Daniel's idea). Code draws the best 2-4 candidates
   into the object's pictures (each rectangle's outline on the floor, as the camera would
   see it) and asks which one matches what it sees: the table at 0° or at 45°. Target:
   the dining table and the sofa turned right on the page.
4. **The model joins views of one object** (problems 5, 6). When boxes or objects could
   be one thing (near on the map, or partial views), the model gets several views
   (zoomed crops, as `vlm_lab/match.ts`) and says same or not. When two rectangles
   overlap, it says whether that can be (a chair under a table: yes; two sofas: no).
   Target: the dining group 5 objects, the cardboard box 1.
5. **Shapes of 2-3 rectangles** (problem 9). When the best single rectangle still covers
   many free cells and misses occupied ones (the L sofa), code offers layouts of two
   rectangles side by side (an L, a straight pair) that fit the cells; the model picks.
   Target: the sofa as one L.
6. **Removal by the ToF** (problems 4, 10). First the cell's history: the PC's helper
   keeps, per cell, when it was last seen free and occupied, and how well (q ≥ 0.3, the
   map's own "good enough"), also outside the window. An object is removed when every
   cell under it was seen free, well, after its last sighting; its legs' cells (where it
   had occupied cells) most of all. A chair whose legs the ToF never saw is not removed
   by this. M8's miss count goes. Target: on the test data no real object removed.

After these: the ToF's distance in the box and "two distances, two sizes" (Measure,
below); the check only if false boxes still do harm; the worker last.

## Questions to the model

Code gives the pictures and the numbers; the model answers by choosing or labelling,
never by giving a place. Every question: a tool call (a wrong call goes back with what to
fix, at most 3 times, as `robot detect`); thinking off at first, temperature 0; each
answer stored with its prompt version and model, so a new prompt can be run again on the
same cases.

| # | question | when | input | output |
|---|---|---|---|---|
| 1 | What objects are in this picture? (detect, built) | every snapshot | the picture enlarged 4.8× (768 × 576); the system prompt (the camera, its height, the labels, "bottom edge where it meets the floor") | per object: label, box `[ymin, xmin, ymax, xmax]` on 0-1000, confidence 0-100 (the one question with numbers: the box) |
| 2 | Which of these rectangles is the object? (step 3) | an object has 2-4 good options from code (turned 0°, 45°, 90°, along a wall; moved a little; sized within its label) | 1-2 of its pictures with the options drawn as outlines on the floor, as the camera sees them, marked A, B, C; the label and each option's size; maybe a top view of the ToF's cells with the same options | A / B / C or none fits; a reason from a list (shape, edges' direction, where it touches the floor); a note |
| 3 | Are these the same object? (step 4) | a box could be one of 1-3 known objects, or two objects might be one (partial views, cut at a side) | the new box as a zoomed crop; each candidate's two best crops; their labels, sizes and how far apart code placed them; the full picture with each candidate's expected box dashed | same as K1 / K2 / K3, new, or ignore (not an object); reasons from a list (same shape, same parts, same size, different shape …); a note |
| 4 | Can these two overlap? (step 4) | two objects' rectangles overlap on the map | a crop of each, their labels and sizes, the overlap on a top view, the picture where both are seen together if any | yes (a chair under a table), no (side by side: code places them apart), or one object; a note |
| 5 | Which layout is this object's shape? (step 5) | one rectangle fits the ToF's cells badly (the L-shaped sofa) | its pictures from 2-3 places with code's layouts drawn in (one rectangle, an L, a straight pair), marked A, B, C; the same layouts on a top view with the ToF's cells | A / B / C or none; a reason; a note |
| 6 | Which of two distances is possible? (after steps 1-6) | the camera's and the ToF's distance to an object disagree | the picture with the box; the label; the size at each distance ("by the camera: 3 m, so 150 × 80 cm; by the ToF: 1 m, so 50 × 27 cm") | camera, ToF, or neither (the label or the box is wrong); code takes the chosen distance |
| (7) | Is this box a real object? (the check; only if false boxes still do harm) | a new box | the picture with the box in red; label, confidence; the size it implies and the label's typical size; the ToF's readings in the box as text | keep / reject; a reason (not an object, part of a wall, shadow, two objects in one box, mostly hidden, too unsure); a better label if any |

## The full design (after the MVP)

The sections below are the full design. **Where M5-M8 set a rule (the box's size,
depth from width, the ToF snap, misses), it replaces the one here; "Next steps" sets the
order and replaces this where they differ (the fit, removal by the ToF).** Each part is
built only when its turn comes; where the MVP already decided something (the gate's numbers, the
typical sizes), start from that.

### The flow per snapshot

1. **Detect** (model): boxes in the picture (as now, picture enlarged).
2. **Measure** (code): each box's edge rays, distance and sizes.
3. **Check** (model): each box kept or rejected; a label vote.
4. **Gate** (code): which known objects the kept box could be.
5. **Match** (model): only if the gate gives one or more candidates: same as one of
   them, new, or ignore.
6. **Fuse** (code): the object's rectangle from all its sightings, worked out on read.

### Measure (`objects/measure.ts`, pure)

In: the box, the snapshot's raw pose and correction, the camera geometry (the boot's
mounting: `cameraGeometry()`), the snapshot's ToF zones. Out, per box:
- **Edge bearings** in the robot frame, from the camera: `atan2(width/2 − x_px, f)` for
  x1 and x2 (pixels = 0-1000 / 1000 × 160). An edge at the picture's side (x1 ≤ 5 or
  x2 ≥ 995) is marked cut: it isn't the object's edge and is not used.
- **The camera's distance** to the front edge's middle (`place.ts` floorPoint on the
  bottom edge). Its doubt: `max(0.03, 0.1 × d²)` m (about 2 px). Bottom edge cut
  (y2 ≥ 995): the distance is at most this; doubt `d / 2`. Bottom edge at or above the
  horizon: no distance.
- **The ToF's distance:** each sure zone's hit point in the robot's frame. Get it from
  `maps.rays(boot, frame)` (`maps/cell_map.ts`) for the snapshot's ToF frame with the
  frame's pose set to zero, so no pose mixes in (the snapshot row's `tof_x`, `tof_y`,
  `tof_yaw` carry the robot's own correction, the zones' points don't: they agree only
  while correction is off on the robot). Measure stays pure: the caller passes the
  points in. Then turned into the camera's picture: then camera frame (pitch + tilt), then pixel
  `u = 80 − f × left / forward`, `v = 60 − f × up / forward`. Only zones whose pixel falls
  inside the box (shrunk 10 % at each side) count. Sorted by distance and split where two
  neighbours differ by more than 15 cm; the nearest group is the object (or something in
  front of it). Its median is the ToF distance, doubt 0.06 m. Never chosen by closeness
  to the camera's distance (far boxes have a useless camera distance; the wall behind
  would win).
- **The distance used:** the ToF's if any, else the camera's, else none.
- **Sizes:** width from the two edge rays at that distance; height from the top edge
  (vlm_lab/measure.ts `sizes()` shows the math); flags for cut sides.
- **The ToF groups as text** for the check: "3 zones at 90-94 cm; 2 zones at 250-258 cm".

### Check (`objects/check.ts`, model)

- **The picture:** 4.8× with the box drawn (red, 4 px).
- **The text:** the label and confidence; the sizes the box implies; a typical size for
  the label (a new `TYPICAL_SIZE` in `labels.ts`, width, depth, height in cm, each a
  range: chair 40-70, 40-70, 75-110; table 60-200, 60-100, 70-80; sofa 150-250, 80-100,
  70-90; plant 20-80, 20-80, 30-150; shelf 40-120, 25-45, 30-200; cabinet 40-120, 35-60,
  50-200; box 10-80, 10-80, 5-80; person 30-50, 20-40, 100-190; animal 20-80, 10-40,
  20-60; object 5-100, 5-100, 5-100; door and doorway 70-90 wide, no depth (lines: never
  fused, shown as lines)); the ToF groups.
- **The tool** `check_box`, called once: `verdict` keep | reject; `reason` one of ok, not
  an object, part of a wall or floor, shadow or reflection, not standing on the floor, two
  objects in one box, mostly hidden, too unsure; `label` (its vote: the same label or a
  better one from the list); `note` (one sentence). The same checking and reminders as
  `session.ts` (wrong call: the errors go back; no call: a reminder; 3 of each, then
  failed).
- **The prompt** in `objects/check_prompt.md`. Start from
  `pc/robot/vlm_lab/prompts/check_draft.md` (it asked for box fixes: drop those parts): what the camera is, how the box is used, keep or reject, the reasons, "don't
  answer in text". No box numbers asked for.
- **Rejected** sightings are kept with their answer but never linked.

### Gate (`objects/gate.ts`, pure)

For a kept sighting and each object of the boot (its fused rectangle so far):
- From the sighting's camera position (map frame), the bearings of the rectangle's four
  corners give its bearing interval and its nearest range `r`.
- **Inside the gate** if the box's bearing interval overlaps the object's, widened by
  `3° + atan(0.3 / r)` on each side; and, when the sighting has a distance `d` with doubt
  `σ`, if `|d − r| < 3 × sqrt(σ² + 0.1²) + the object's depth / 2`.
- **Never** an object that already has a sighting from the same snapshot run (two boxes
  in one picture are two objects).
- Out: the candidates, best overlap first, at most 3.

### Match (`objects/match.ts`, model)

- **No candidate:** a new object, without asking.
- **One or more:** one call. The model sees:
  - the new sighting as a zoomed crop (the box with 35 % margin, enlarged to fit
    768 × 576, nearest neighbour, the box drawn after);
  - each candidate (K1, K2, K3, in an order shuffled by the sighting's id) as its two best
    sightings' crops (closest, not cut at a side, kept), with its label votes, sizes, and
    how far it is from the new sighting's place;
  - the new full picture with each candidate's **expected box** drawn dashed and labelled
    (its rectangle's corners projected into the picture: columns from the bearings, rows
    from range and the label's typical height), or the text "K2 is out of this picture's
    view".
- **The tool** `decide`: `decision` same | new | ignore; `same_as` K1-K3 (only for
  same); `reasons` from: same shape, same parts, same size, same place, different shape,
  different size, different place, not an object, unsure; `note`.
- **The prompt** in `objects/match_prompt.md`. Start from
  `pc/robot/vlm_lab/prompts/match.md` (tested). It must say: places are rough, labels
  wobble, the same object looks different from near and far; overlap on the map is fine
  (a chair under a table is two objects).
- **After the answer:** same → a link to that object; new → a new object; ignore → the
  sighting is marked and not linked.

### Fuse (`objects/fuse.ts`, pure; worked out on read)

- **An object's rectangle:** centre x, y, width, depth, angle, in the map frame.
- **One sighting:** as `place.ts` does now, with the measured distance.
- **Several:** the rectangle that best explains all of them (Nelder-Mead over the five
  numbers, from the newest single placement):
  - for each uncut edge: the angle between the rectangle's outermost corner, as seen
    from that camera, and the box's edge ray. Doubt 1.5° plus 3° of pose heading;
  - the range from that camera to the rectangle's nearest point against the sighting's
    distance, with its doubt;
  - size: a soft pull towards the label's typical size (30 % doubt); the depth towards the
    label's depth while all views come from within 30° of each other (one side only);
  - sightings from one stand share one weight (they share one pose error);
  - a robust loss (Cauchy, scale 2 × doubt), so one wrong link can't drag the rectangle;
    a sighting more than 3 doubts off is flagged, and its link shown on the page.
- **How sure:** "sure" with two or more stands at least 20° apart, else "maybe". The page
  draws maybe dashed.
- **The label:** the vote most supported: each check's label vote weighted by the
  detection's confidence and `1 / (1 + distance in m)`.
- **The pose:** each sighting's snapshot by its raw pose and `outlines.correction(boot,
  sequence)` (`correction.ts` corrected()), the frame the page draws in.

### Storage (`objects/db.ts`, schema in `store.ts`)

Follow how `store.ts` added columns before.
- **Runs kept** (only when two prompts must be compared): `detect_runs` has
  `snapshot_id` as its primary key, and DuckDB can't drop it in place. So: create
  `detect_runs_v2` and `detections_v2` with a `run` column (key snapshot_id + run), copy
  the old rows as run 1, drop the old tables, rename the new ones, all in one
  transaction in `store.ts`'s schema step; `runOf`, `transcriptOf` and `saveRun` read the
  newest run. Test it on a copy of the database first.
- **`sighting_checks`:** snapshot_id, run, n, verdict, reason, label, note, prompt_version,
  model, seconds, transcript, answered_at.
- **`objects`:** object_id (`<boot>-o<k>`, never reused), boot_id, created_at (sequence),
  gone (false; for later).
- **`object_links`:** object_id, snapshot_id, run, n, how (`gate` | `model`), linked_at.
- **`match_answers`:** snapshot_id, run, n, candidates (JSON of ids in the order shown),
  decision, same_as (object_id), reasons, note, prompt_version, model, seconds,
  transcript.
- **`map_objects` and `object_detections`:** gone (M3).
- Detect run again on a snapshot: the old run's links are removed; its answers stay.
  An object left without links is not shown.
- **Linking a boot again** (`robot objects_run all` on a boot already linked): its
  objects and links are cleared, then made again in snapshot order. A new object stores
  a link with how `gate`.
- **Where the page gets objects:** `pageObjects(store, outlines, boot, n)` (as in M3),
  rectangles in the map frame, drawn as they are.

### The worker (`objects/worker.ts`)

- One per server, set up in `main.ts`; its own serial queue (not the robot's
  `CommandQueue`). One model call at a time.
- **Fed** from ingest's `stored` callback (main.ts) when `robot config objects on`
  (a new `Config.objects`, default off), and by `robot objects_run [n|all]` for stored
  snapshots of the newest boot.
- **Per snapshot:** detect (if no run yet), then per box measure, check, gate, match,
  link. Snapshot order.
- **About 30-50 s a snapshot** (3 boxes, 2-9 s a model call). It may lag behind a drive.
- **State** in `robot status` (`objects: 12 waiting`) and the log (one line a snapshot:
  "objects 105: 2 boxes; box → o3 (model: same), table rejected (part of a wall)").

### Commands and the page

- `robot detect n`: as now, with the enlarged picture, keeping runs.
- `robot objects_run [n|all]`: the worker over stored snapshots.
- `robot objects [n]`: the snapshot's sightings with their check and match answers and
  their objects.
- `robot object <id>`: one object: rectangle, how sure, label votes, sightings, flagged
  links.
- `GET /api/snapshots/<boot>/<n>/objects`: the snapshot's sightings and answers, and the
  boot's objects as fused from the sightings up to n.
- **The page:** one rectangle per object (label colour, dashed if maybe); the shown
  snapshot's boxes coloured by verdict; clicking an object shows its sightings' rays.

## Steps

Each step ends green and reviewed; its result is looked at on boot `5f73eb67`.

Steps 1-5 are the MVP's M1-M3 plus the measure and the edge-ray fuse; build the MVP
first, then continue here.

1. **Detect enlarged, runs kept.** `session.ts` sends the 4.8× picture (prompt version 7:
   same text); `detect_runs` / `detections` keep runs. Done when: `robot detect` on 20
   test snapshots gives the boxes on the 0-1000 grid as before, and the 13 Dec numbers
   hold (vlm_lab README).
2. **Measure.** `measure.ts` with tests: a synthetic zone hit 1 m ahead lands inside a
   box around it and not in one beside it; edge bearings; cut flags; the ToF group split.
   Done when: on the test boot the box's ToF distance is used where the ToF hits it, and
   the chair's far boxes have no ToF distance (the wall is outside their rows).
3. **Gate and fuse, code only.** Pure, with tests: synthetic chair-like objects seen from
   3 stands with 2° and 10 cm noise come out within 10 cm; one wrong link is flagged and
   moves the rectangle less than 5 cm; two boxes in one picture never share an object.
4. **Link by the gate alone** (no model yet): no candidate → new, one → link, several →
   the best overlap (counted). Tables `objects`, `object_links`. Done when the counts on the test
   boot are written down (objects per real object: the list under "How a step is
   judged").
5. **The page and the commands** show the new objects (done in M3 for the MVP's objects).
6. **Check** with the model (`check.ts`, prompt, `sighting_checks`), tests with a fake
   chat (as `session.test.ts`).
7. **Match** with the model (`match.ts`, prompt, `match_answers`), tests with a fake
   chat. Done when the test boot's counts are compared with step 4's.
8. **The worker** and `robot config objects`, `robot objects_run`.

Later (not in this plan's first pass): a second pass that links a boot again in one
batch; `views_of_area` as a tool for the model (tested: vlm_lab/views.ts). (The cell-map
fit for solid objects and the misses: M7 and M8.)

## How a step is judged

- Claude looks at the snapshots, the model's answers and the page (decided, Daniel).
- Numbers from code, on boot `5f73eb67`:
  - **The dining table and the chairs round it first** (the chair-like objects the robot
    kept stopping at), then the others.
  - **Objects per real object:** the cardboard box (seen in 2, 13, 96, 104, 105, 132,
    150, 171, 172, 192), the office chair (9, 79-94, 130, 149-160, 181-182), the pouf
    (100, 101, 112, 115, 118, 119, 134), the plant pot on wheels (124-128, 139-147). One
    each is the goal; note that the chair and the pot roll, so they may truly be in more
    than one place over the run.
  - **The camera's distance against the ToF** where the ToF hits the object.
  - **Free floor under solid objects** (`vlm_lab/free.ts`): a box, cabinet or shelf
    mostly free is placed off or drawn too big. Chairs and tables are mostly free by
    nature.
  - **Flagged links** and rejected sightings, by reason.

## Other approaches considered (first review)

- **Objects as wedges.** Each sighting is the wedge between its edge rays; objects are
  where wedges from several views overlap. Taken in part: fuse uses the edge rays.
- **ToF islands first, the camera only names them.** One object per cluster of occupied
  cells. Blind to chair-like objects, the main case here; maybe later for solid ones.
- **Link in code, check once per object after a drive.** Fewer model calls, no order
  effects, not live. Close to the "second pass" under Later.

## How an expert would approach this

**A second opinion, not instructions.** Written by a fresh reviewer asked to think as an
expert (13 Dec). Read it for what to watch out for. Where it differs from the sections
above, the sections above win; a change to them needs Daniel's yes.

### What to take into account

- **The heading error is the biggest one.** 6.5° at 2 m is 23 cm sideways; a box edge is
  off by 1-2°.
- **Errors that move together don't average out.** Seven sightings from one stand share
  one heading error. They agree with each other and are still all wrong. Only views from
  different stands, at different angles, catch it.
- **Rays need an angle between them.** Rays from nearly the same direction meet anywhere
  along their line. A place is only sure across when the views differ by 20° or more.
- **Agreeing is not being right.** "Rays within 3-10 cm" means they agree with a point
  fitted to them. Only a measured place says how far off it is.
- **A fixed bias looks like noise.** A camera aimed 1° off (yaw is assumed 0) bends every
  ray one way; seen from opposite sides, the rays spread.
- **The box is not the object.** Each view shows another face. The footprint is the shape
  inside all views' edge rays, not one point.
- **Linking is where most errors start.** One wrong link pulls a place 50 cm. Two boxes
  in one picture are two objects. A missed link makes a ghost copy.
- **Things move.** The office chair and the plant pot roll. Not seeing an object where it
  should be is evidence too.
- **The model is not steady.** The same picture gave different finds at 4.8× and 6×. It
  may favour the first candidate, or lean to "same", or follow the numbers it is told.
  8 of 9 is a small sample: the true rate could be anything from about 50 % to 99 %.
- **The pose must be the picture's own,** taken while the robot stands still.

### What to check first, in this order

1. **A truth set for one boot** (boot `5f73eb67`). Daniel measures 4-6 objects from two
   walls with a tape (box, pouf, plant pot, office chair, a table leg). Rough is fine:
   ±3 cm against errors of 10-50 cm. Then mark which snapshots show which object
   (`views_of_area` helps). That gives the true links.
2. **The pose question, against the truth.** Fuse each object with odometry, with the
   corrected pose, and with the corrected pose plus the camera's turns. The one nearest
   the tape wins. This settles "Which pose" with a number, not a choice.
3. **The heading's effect.** Add ±2° and ±5° to the headings and fuse again. If places
   move more than 10 cm, the heading needs fixing before the phases are worth building.
4. **The box edges.** Mark the edges by hand in 20 pictures; compare with the model's.
   Run detect three times to see how much its boxes jitter.
5. **Detect's recall.** On the 20 marked pictures: found, missed, made up. Over three
   runs, to see how steady it is.
6. **The gate.** With the true links: how many true matches fall outside the reach of
   phase 4, and how many wrong candidates fall inside. Tune the reach here, by code alone.
7. **The model's match**, on 30+ pairs, hard ones included (two chairs alike, an object
   moved). Shuffle the candidates' order; ask again to see if the answer holds.
8. **Is the check needed?** On the marked set: how many false boxes code rules alone
   (sizes, ToF, on the floor) throw out, and how many more phase 3 adds.

### Best practices that apply here

- **An uncertainty on every estimate.** Each place with how sure it is across and in
  depth, drawn on the map. Later only sure objects become obstacles.
- **The test set and the numbers fixed before tuning.** Then a second boot, not used for
  tuning, to check the result holds.
- **Each model answer stored with its prompt's version,** the model and its settings. A
  new prompt can then be run again on the same sightings and compared.
- **A log of failures, counted:** rejects by reason, flagged links, bad answers, timeouts.
- **New objects start as "maybe".** They count only after two sightings from different
  stands.

### Where the plan agrees

- Observations stored, places worked out again (what is stored).
- Code measures, the model judges; no coordinates from the model.
- Many rays fused, not one distance (phase 5).
- A geometric gate before the model (phase 4), and `views_of_area` as a code tool.
- The second pass after a drive (phase 6).

### Where an expert would do it differently

- **How we judge a phase:** a fixed truth set and fixed numbers (place error in cm,
  detect's recall, wrong and missed links, objects per real object), not Claude looking
  at snapshots.
- **Phase 2 and 5:** carry the pose's error into each ray, counted once per stand, not
  once per sighting. Say how wide the views' angles are. A fit with one stand only is
  marked unsure.
- **Phase 4:** two boxes in one picture can never be the same object; code says so
  before the model. Link in one batch after the drive first; live linking can come later.
  Shuffle the candidates' order.
- **Phase 5:** a fit that weighs far misses less, so one wrong link can't drag it; it
  flags that link.
- **Phase 3:** keep it only if check 8 shows it helps.
- **A missing piece: objects that go.** When `views_of_area` says an object should be in
  view, clear, and detect doesn't find it, count a miss. After a few misses it is gone.
  Without this, moved chairs leave ghost obstacles.
- **"Which pose"** (open for Daniel): a test, check 2, not a choice.

## Open for Daniel

- **Yes or no** to the next steps 1-6 and their order.
- **Chairs called table:** round the dining table the model never said chair; 8
  "table" objects at M4. M5-M8 don't change labels; next step 4 (the model's match) and the
  two sizes may.
- **A boot's mounting after a calibration:** `npm run place-objects -- --from-file` set
  it and is gone; objects now use each boot's own copy. Nothing sets it now.
- **Old runs:** `detect_all` skips a snapshot with any run, also a raw-picture one
  (prompt 6 and before). Run `robot detect n` again on those if they must count.
- **The cardboard box stays two objects** after M5-M8 (their fronts ~26 cm apart): the
  judging goal is one. Next steps 2-4 may join them.
- **A tape-measured truth set** (the expert's check 1): 4-6 objects of boot `5f73eb67`
  measured from two walls, if they still stand where they stood on 12 Dec. It would tell
  how right a fused place is (the tests only show the rays agree), and settle the pose
  question (the expert's check 2) with a number.
- **The corrected heading:** the camera pairs say it is off by up to 6.5° at times (23 cm
  sideways at 2 m). The fusion's 3° heading doubt allows for it; if objects come out
  doubled, this is the first suspect.
- **Thinking on in the worker:** slower, maybe better. To test after step 7. Until then
  everything for objects runs with thinking off (`robot detect`'s own default, thinking
  on with `REASONING_BUDGET`, is left as it is).
