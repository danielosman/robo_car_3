# Placing camera objects on the map — plan (13 Dec 2026)

Written so a fresh agent can build it from this file alone. **The MVP is agreed (Daniel,
13 Dec). M1-M4 are done (CHANGELOG, 13 Dec): built, and judged by Daniel on the page.
Next: the fixes from his look, M5-M8, then "After the MVP".** The rest of the design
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
  - **Daniel looks after M8:** stop, give Daniel the test page's address, and wait for
    his look before "After the MVP".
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
  Fix those first (M5-M8), then "After the MVP". Free floor alone never deletes an
  object: chairs and tables are mostly free floor to the ToF, and they are the main case.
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
  new one; one rectangle per object, sized by `TYPICAL_SIZE`. Nothing about objects is
  stored. ARCHITECTURE.md, `objects/`, says how.
- `robot objects [n]` and the page (`/api/snapshots/<boot>/<n>/objects`) show them; the
  page draws them as they come.
- **At M4** (the test data, snapshot 195): 30 objects, 131 of 240 boxes with several
  objects in their gate (CHANGELOG, 13 Dec).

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
- Each object is one rectangle: a fused point from all its boxes, sized by the label.
- The page and `robot objects` show the objects.

### M1-M4: done (13 Dec)

- Built as "How it works now" says, then judged by Daniel; what was found is in the
  CHANGELOG. The MVP's numbers (the gate, the doubts, stands, sure) are in `link.ts`.

## Fixes from M4 (M5-M8, agreed 13 Dec)

Each step ends as "How every step ends" says. All in `objects/` (`link.ts` unless said),
worked out on read as now; nothing new stored. Check each on the test data with `robot
objects 195`, the page, and, from `pc/robot/`, `BOOT=5f73eb67 ROBOT_API=http://127.0.0.1:8091
node vlm_lab/free.ts 195` (free floor under each rectangle), against `objects_195.json`.

### M5: the box's size, shown

- **What:** the size a box implies, next to its label's, so a person (now) and the
  model (later: "After the MVP" 1, the check) can see a box that can't be. 13 Dec: the
  "doorways" in 174 and 191 are ~20 cm wide; a doorway is 70-90 cm.
- **Shown only, nothing left out:** labels wobble (the pouf called sofa is 55 cm wide),
  and chair and table legs come as real 3-12 cm "table" or "object" boxes.
- **The rule** (one owner: `place.ts` `place()`, which has the label, the floor, the box
  and the width): `size` is `too_small` below half the label's smallest width
  (`TYPICAL_SIZE`), `too_big` above twice its largest, else `ok`; `unknown` when the
  width is only "at least": not on the floor (`floor` not `floor`), or a side at the
  picture's edge (x1 ≤ 5 or x2 ≥ 995).
- **Out:** `size` and the width (cm) per box in `robot detect`, `robot objects` and the
  page's `here`. The page writes the width after the label ("doorway 20 cm wide") and
  draws a `too_small` or `too_big` box grey (`unknown` keeps its label's colour;
  dashed already means "not on the floor": `app.js` `drawBoxes`).
- **Tests:** a 20 cm doorway is `too_small`, a 45 cm chair `ok`, a box cut at a side
  `unknown`.
- **Done when:** 174's and 191's doorways show `too_small` on the page; the counts per
  label and `size` in the CHANGELOG.

### M6: depth from what was seen

- **What:** a rectangle as deep as the label's middle (`TYPICAL_SIZE`) is too deep for a
  small thing: the cardboard box (~25 cm) is drawn 45 cm deep, a 5-20 cm "object" 53 cm
  (object 30 at M4, `objects_195.json`: a chair leg drawn as a 5 × 53 cm sliver).
- **The rule:** depth = the rectangle's width (as `link.ts` `rectangleOf` gives it: the
  boxes' median, raised to the label's smallest), clamped to the label's depth range
  (`TYPICAL_SIZE`): a chair 45 wide is 45 deep, a sofa 150 wide 100 deep, a 5 cm "object"
  5 deep. A table leg stays 60 × 60 (the table's smallest width): accepted for now. The
  gate uses the same depth (today the label's middle).
- `labels.ts` `DEPTH_M` (one box's own rectangle in `place.ts`) then has no reader on
  the map: remove it and what only it uses in `place.ts`, if nothing else needs them
  (the `vlm_lab` scripts use `place()`'s `cx`, `cy`, `angle`: keep them working, or
  change those scripts).
- **Tests:** a 20 cm box gets a 20 cm deep rectangle; a 150 cm sofa 100 cm.
- **Done when:** `free.ts 195`: the free floor under the two cardboard-box objects (M4:
  94 % and 73 %) and the thin "objects" is lower; numbers in the CHANGELOG.

### M7: solid things sit on the ToF's hits

- **What:** the ToF sees solid things well, the camera places them roughly: the
  cardboard box's two objects at M4 sat 15 and 36 cm from the ToF's hits (around
  (83, 45) cm), with 73-94 % free floor under them.
- **Solid labels:** box, cabinet, shelf, sofa, plant (a pot down to the floor). Not chair,
  table or object (see-through, or unknown).
- **Blocked cells:** the PC's cell map at snapshot n, columns `BLOCKED` or `OVERHANG`
  (`snapshot.ts` `COLUMN`), from `maps.viewAtSnapshot(boot, n)`: 0.1 m cells, the
  window's `columns` (`[ix * cellsY + iy]` from `originX`, `originY`) over its tiles
  (20 × 20 cells each, tile (tx, ty) starting at cell (tx × 20 − 10, ty × 20 − 10); their
  columns packed, unpacked by `snapshot.ts` `tileColumns`), as `vlm_lab/lab.ts`
  `cellsOf` reads the page's JSON. Its frame is the corrected one, as the objects'. No
  view (null): nothing blocked. `objectsAt` gets `maps` as a new argument; both its
  callers have it (`objects/api.ts` `ctx.maps`, and `pageObjects` from
  `snapshots_api.ts`); `objectsOf` gets a lookup `blocked(x, y)` (pure: the caller
  passes it).
- **The rule,** after linking (the gate, and M8, keep the unmoved point): the blocked
  cells whose centre lies across the rectangle's width and within 20 cm before or behind
  its front edge, each with its offset along the mean viewing direction (− nearer the
  cameras). With 2 or more, the rectangle moves along that direction only (never
  sideways: directions are good, distances are not) by the median offset of the cells
  within 10 cm of the smallest offset (the object's nearest face, not one stray cell).
  With fewer it stays: `tof: none`. `robot objects` shows `tof` per
  solid object (`moved 12 cm`, `none`).
- **Labels wobble** (the office chair was called cabinet): a see-through thing called
  solid snaps to its base or legs, which is fine; note such cases.
- **Tests:** a box whose cells are 15 cm nearer moves 15 cm along the view and not
  across; a wall 30 cm behind the front edge doesn't pull it; a chair never moves.
- **Done when:** `free.ts 195`: the box, the cabinets, the shelf and the plant pot each
  under 40 % free floor, or the cause noted (the shelf, 9 at M4, has no blocked cell
  within 20 cm: its nearest is 35 cm behind, so it won't move); each move in the CHANGELOG; no object
  pulled onto a wall (looked at on the page).

### M8: misses, counted and shown (the rule for "gone" chosen after)

- **What:** a false object, or one that moved (the office chair and the plant pot roll),
  stays forever. An object should go when the camera looks at its place, close and
  clear, and detect finds nothing there. But detect also misses real objects often (a
  rough count on the test data: real objects have 4-6 stands that missed them), so the
  rule for "gone" is chosen from the counts, with Daniel: this step counts and shows.
- **A miss:** a later snapshot (after the object's first box) with an ok detect run,
  whose camera sees the object's fused point (the unmoved one, as the gate's): within
  the view minus 5° at each side, 0.4-2.5 m away, no `BLOCKED` or `OVERHANG` cell (M7's
  lookup: the cell map at n, for every past snapshot) on the line of sight from 0.15 m
  out to 0.2 m short of the point (as `vlm_lab/views.ts`), and none of its boxes inside
  the object's gate. Counted by stand ("Words"): one stand's misses count once.
- **Out:** `robot objects` gives each object's seen stands, missed stands, and its
  last sighting; the page writes "missed 3×" beside an object missed from 2 or more
  stands. Nothing is removed yet.
- **Cost:** a page step now takes 0.07 s, the cell map 0.03 s once kept (0.4 s on its
  first read); with the misses a step must stay under 0.5 s: measure it.
- **Tests:** an object missed from 3 stands has 3; misses from far, from behind a
  blocked cell, or from one stand 5 times count as described.
- **Done when:** the table per object (seen stands, missed stands, misses since its last
  sighting) in the CHANGELOG, a few missed views of real objects looked at (why detect
  missed them), and a proposed "gone" rule for Daniel from that (e.g. misses since the
  last sighting from 3 stands; the test data's real objects must stay, a rolled chair
  should go). Then stop for his yes.

## After the MVP, in this order (after M5-M8)

1. The ToF's distance in the box (Measure, below) and the edge rays in the fit.
   **Then test (Daniel's idea, 13 Dec): two distances, two sizes, the model says which is
   possible.** Where the camera and the ToF disagree, code works out the object's size at
   each ("by the camera: 3 m, so 150 × 80 cm; by the ToF: 1 m, so 50 × 27 cm") and asks
   which is possible for the label, or neither (then the label or the box is wrong). The
   model answers a question of meaning and never types numbers; code takes the distance
   it chose. It would catch the ToF hitting something in front (snapshot 2: the box
   before the sofa makes the sofa 59 cm wide). Limits: height only when the top isn't
   cut off; no ToF in the box, no choice. Test on the 13 Dec boxes where the two
   disagree before building it.
2. The model's match, only when the gate gives two or more objects or a doubtful one;
   from here links are stored (Storage, below).
3. The check, only if the counts show false boxes do harm.
4. The worker, last.

## The full design (after the MVP)

The sections below are the full design. **Where M5-M8 set a rule (the box's size,
depth from width, the ToF snap, misses), it replaces the one here; "After the MVP" sets
the order (match before check).** Each part is built only when its turn comes in
"After the MVP"; where the MVP already decided something (the gate's numbers, the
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

- **Chairs called table:** round the dining table the model never said chair; 8
  "table" objects at M4. M5-M8 don't change labels; "After the MVP" 1 (two sizes) and
  the check may.
- **The gate is wide for far boxes:** 131 of 240 boxes had several objects in it (the
  distance doubt grows as d²). If far boxes still join the wrong object after M5-M8, a
  tighter distance part is the first thing to try.
- **A boot's mounting after a calibration:** `npm run place-objects -- --from-file` set
  it and is gone; objects now use each boot's own copy. Nothing sets it now.
- **Old runs:** `detect_all` skips a snapshot with any run, also a raw-picture one
  (prompt 6 and before). Run `robot detect n` again on those if they must count.
- **The cardboard box stays two objects** after M5-M8 (their fronts ~26 cm apart): the
  judging goal is one. A tighter gate, or the model's match ("After the MVP" 2), may
  join them.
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
