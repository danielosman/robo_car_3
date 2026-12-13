# Placing camera objects on the map — plan (13 Dec 2026)

Written so a fresh agent can build it from this file alone. **The MVP is agreed (Daniel,
13 Dec): build M1-M3, then stop for Daniel's verdict (M4).** The rest of the design
comes after it, each part only when its turn comes. The research behind it is in the
log at the end; "How an expert would approach this" is a second opinion, not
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
     server, and its result written in the CHANGELOG (numbers, and what looked wrong).
  3. **Reviewed:** a fresh reviewer subagent (AGENTS.md "Code review": it reads Daniel's
     guide itself and only reports). The main session fixes what it finds, runs 1 and 2
     again, and asks a fresh reviewer again if the fixes were large.
  4. **The docs** updated as in "Rules" above.
  - **A check that fails:** fix it within the step. If it can't be fixed, or the fix
    would change the plan, stop and ask Daniel; don't go on to the next step.
  - **M4 is Daniel's:** after M3, stop, give Daniel the test page's address, and wait for
    his verdict before anything after the MVP.
- **No robot needed.** Everything runs on stored snapshots. Use a test server on a copy
  of the database (README "The page without the robot"; `pc/robot/vlm_lab/README.md`
  "Set-up"). Never start, stop or write to Daniel's own server or database.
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
- The MVP first (M1-M3); Daniel judges M4 on the page.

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

## How it works now (before this plan)

- `robot detect n` (`objects/api.ts`, `session.ts`): the raw 160 × 120 picture to the
  model; boxes `[ymin, xmin, ymax, xmax]` on 0-1000 (`labels.ts`); each checked and saved.
- `objects/place.ts`: one rectangle per box from its bottom edge, by the snapshot's raw
  odometry pose; depth per label (`labels.ts` DEPTH_M).
- `objects/db.ts`: tables `detect_runs`, `detections`, `map_objects`,
  `object_detections` (schema in `store.ts`). A new run replaces the snapshot's old one.
- The page (`public/app.js` drawObjects) draws every sighting's rectangle, corrected by
  its snapshot's correction.

## The first version (MVP)

Proposed by a fresh reviewer, **agreed by Daniel (13 Dec).** It gives the main
value (one rectangle per real chair-like object, not five copies) with code only: no
model call besides detect, nothing new stored. Build this first; the full design below
comes after it, step by step.

### What the MVP does

- Detect runs on every snapshot of a boot, on the enlarged picture.
- Objects are **worked out on read**, from the stored boxes, in snapshot order: each box
  joins the known object it fits (the gate) or starts a new one. Nothing about objects is
  stored: change the code, and every object changes with it.
- Each object is one rectangle: a fused point from all its boxes, sized by the label.
- The page and `robot objects` show the objects.

### M1: detect on the enlarged picture, for a whole boot

- **The picture:** in `objects/api.ts` (detect's `run`), read the PNG with
  `snapshot.ts` `readGrayPng`, enlarge it to 768 × 576 by nearest neighbour (the source
  pixel of output column x is `floor(x × 160 / 768)`, the same for rows with 120 / 576),
  and write it back as a grey PNG (export a `grayPng(width, height, pixels)` from
  `snapshot.ts`, built on its private `png()`).
- **Gemma only.** For a Qwen model (`promptFor` family `qwen`) send the raw picture: its
  boxes come in pixels against `labels.ts` `PICTURE_PX` (160 × 120).
- **The prompt text stays as it is** (it says 160 × 120: that is what was tested).
  `PROMPT_VERSION` 7, its comment: "the picture enlarged 4.8× (768 × 576)".
- **Runs are replaced as now** (no schema change).
- **A batch command:** `robot detect_all [--from=n]`: detect on every snapshot of the
  newest boot that has no run yet, from n on, thinking off, one at a time; one log line
  each; answers when done with how many ran, failed, and the boxes found. 195 snapshots
  take about 15 min.
- **Done when:** on boot `5f73eb67` (a test server, see "For the fresh worker"),
  snapshots 2 105 112 132 172 192 9 101 104 115 118 119 128 139 140 146 87 93 94 152
  give about 38 boxes in all (13 Dec: raw 32, enlarged 38), and where the ToF hits the
  object (2, 105, 112, 132, 172, 101, 104, 118: the box or the pouf in each) the camera's
  distance is within about 6 cm of the ToF's on average (13 Dec: 4.8 cm). Get the ToF
  numbers with `vlm_lab/detect.ts` (its README).

### M2: objects from boxes (`objects/link.ts`, pure, with tests)

`objectsOf(sightings, camera)`, the sightings in snapshot order. A sighting: sequence,
n, label, confidence, bbox, the snapshot's pose in the map frame (raw pose corrected by
`outlines.correction(boot, sequence)`: the correction the PC had at that snapshot),
pitch.
- **Left out:** boxes not placed (`place.ts` floor `above_horizon` or `too_far`), doors
  and doorways (lines), persons and animals (they move).
- **Per sighting:** the camera's position in the map frame; the box's middle ray (the
  bearing of the middle of x1 and x2); the camera distance `d` (`place.ts` distanceM) with
  doubt `max(0.05, 0.1 × d²)` m; the width (`place.ts` width).
- **The gate** against each object so far: the object's point seen from this camera
  gives a bearing and a range `r`. Inside if that bearing lies within the box's edge
  bearings widened by `3° + atan(0.3 / r)` each side, and `|d − r| < 3 × sqrt(doubt² +
  0.1²) + depth / 2` (depth: the object's label depth). Never an object that already has
  a box from the same snapshot.
- **Several inside:** the one whose bearing is nearest the box's middle; counted (shown
  by `robot objects`). **None:** a new object.
- **An object's point** after each new link: the least-squares point of
  `vlm_lab/fuse.ts` (each ray's sideways miss with doubt `0.03 + 0.035 × range` m, each
  distance with its doubt; Gauss-Newton, 20 rounds, from the mean of the single points).
  Sightings of one stand (camera within 10 cm and 10° of the stand's first snapshot, in
  snapshot order) share one weight: each gets 1 / (how many in that stand).
- **Its rectangle:** the point is the front middle. Width: the larger of its sightings'
  median width and the low end of the label's typical width. Depth: the middle of the
  label's typical depth. The front edge square to the mean viewing direction (the mean of
  the unit vectors from each camera to the point); the centre half the depth behind the
  point. Typical sizes: `TYPICAL_SIZE` (Check, below), added to `labels.ts` now.
- **Its label:** the label with the largest sum of `confidence × 1 / (1 + d)`.
- **How sure:** `sure` with two or more stands whose viewing directions differ by 20° or
  more, else `maybe`.
- **Tests:** a chair-like object (60 × 60 cm) seen from 3 stands with 2° and 10 cm noise
  comes out within 10 cm; two boxes of one snapshot never join; a box 1 m beside an
  object starts a new one; a stand of 5 snapshots counts as much as a stand of 1.
- **Done when:** the tests pass, and `objectsOf` run on boot `5f73eb67`'s boxes (from M1)
  gives a list (by a small script or a test with the stored boxes) whose counts per
  label are written in the CHANGELOG: how many objects, how many boxes had several
  objects in their gate.

### M3: show them

- **`objects/db.ts`:** `pageObjects(store, outlines, boot, n)`: the boot's boxes from
  snapshots up to n, their poses (the snapshots row's `x, y, yaw, pitch` back to raw
  odometry with `store.rawPose`, as `api.ts` does) corrected by
  `outlines.correction(boot, sequence)`, the boot's mounting (`store.mountingOf`); then
  `objectsOf`. Rectangles in the map frame. `snapshots_api.ts` passes its `outlines` in.
  The first read of a boot builds its outline map (~35 s for this boot).
- **The page** (`public/app.js` drawObjects): draws `objects.map` as it comes, **without**
  correcting it again (today it corrects each by its snapshot's correction: that must go).
  One rectangle per object in its label's colour; dashed if `maybe`; the shown snapshot's
  boxes still drawn on the picture.
- **`robot objects [n]`:** the objects up to n: id (its number in order), label, centre,
  width, depth, angle (cm, degrees), sure or maybe, its snapshots; then the count per
  label and how many boxes had several objects in their gate. `--transcript` stays as
  it is.
- **Stops:** `saveRun` no longer writes `map_objects` and `object_detections`; those
  tables, `place_again.ts` and `npm run place-objects` go (places are worked out on
  read). Update `objectOut`, `StoredObject`, the help texts in `objects/api.ts`, and
  `detect_save` (it calls `saveRun`).
- **Done when:** on the test server at snapshot 195 the page shows one rectangle per
  object from M2's list (no per-sighting rectangles left, none corrected twice: an
  object seen from both sides of the room sits in one place), `robot objects` prints the
  same list, `robot detect` and `detect_save` still work, and the help texts match.

### M4: Daniel judges it on the page

- The worker runs `robot detect_all` on boot `5f73eb67` on its own test server (a copy of
  the database, its own ports: "For the fresh worker"), and gives Daniel that page's
  address at snapshot 195. Daniel judges the objects on the map by eye.
- **Goal:** one rectangle per real object, chair-sized for each dining chair, where the
  object stood.
- `robot objects` gives the list (label, place, size, sure or maybe, its snapshots) for
  the CHANGELOG.
- **Only a rough first guess if one is needed:** `doc/room_outline_12dec.svg`, drawn by
  hand in odometry's frame. Wrong in some details (Daniel, 13 Dec: the second plant's
  place, the second door). Not used to judge.

### After the MVP, in this order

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

The sections below are the full design. Each part is built only when its turn comes in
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
- **`map_objects` and `object_detections`** (one per sighting) stay until the page reads
  the new objects (step 5), then go.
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
5. **The page and the commands** show the new objects; `map_objects` /
   `object_detections` go.
6. **Check** with the model (`check.ts`, prompt, `sighting_checks`), tests with a fake
   chat (as `session.test.ts`).
7. **Match** with the model (`match.ts`, prompt, `match_answers`), tests with a fake
   chat. Done when the test boot's counts are compared with step 4's.
8. **The worker** and `robot config objects`, `robot objects_run`.

Later (not in this plan's first pass): a second pass that links a boot again in one
batch; `views_of_area` as a tool for the model (tested: vlm_lab/views.ts); the cell-map
fit for solid objects; objects that go (seen missing where they should be).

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

- **A tape-measured truth set** (the expert's check 1): 4-6 objects of boot `5f73eb67`
  measured from two walls, if they still stand where they stood on 12 Dec. It would tell
  how right a fused place is (the tests only show the rays agree), and settle the pose
  question below with a number.
- **The corrected heading:** the camera pairs say it is off by up to 6.5° at times (23 cm
  sideways at 2 m). The fusion's 3° heading doubt allows for it; if objects come out
  doubled, this is the first suspect.
- **Thinking on in the worker:** slower, maybe better. To test after step 7. Until then
  everything for objects runs with thinking off (`robot detect`'s own default, thinking
  on with `REASONING_BUDGET`, is left as it is).

## Research log (draft; moves to the CHANGELOG when the plan is final)

Kept here on Daniel's request (13 Dec), so the work survives a lost session. Scripts,
prompts, results and pictures: `pc/robot/recordings/object_tests_13dec/` (not in git).
Full numbers: CHANGELOG, 13 Dec, "tests for placing objects once".

### Round 1: the phases tried on Gemma 4 31B, thinking off

- **Set-up:** a test server (port 8091) on a copy of the database; boot `5f73eb67`;
  corrected poses from the outline maps.
- **Worked:**
  - Detect and place with the corrected pose (it matches the map's own robot pose).
  - Sizes catch wrong labels: the "box" 36 cm tall is the pouf.
  - The ToF inside the box gives the distance where it hits the object.
  - Same-or-not from zoomed crops: 8 of 9 right.
  - Fusing the box's 7 sightings: rays within 3-10 cm of one point (agreement only).
  - A fit to the cell map by code.
- **Didn't work:**
  - The model fixing its own box: it names the problem, rarely changes the numbers, as
    often worse as better. A zoomed crop didn't help.
  - Picking the bottom edge from lines 2-3 px apart: chance.
  - Picking a placement on the cell map, counting its squares: too rough (it chose a
    rectangle on free floor, "covers the black cells").
  - The ToF in the box as a plain fact: misleads when something stands in front.

### Round 2: `views_of_area` by code

- The snapshots whose camera saw the box's fused place: 10, the box in every one; 2 of
  them (13, 96) never run through detect; 5 views blocked by the table's legs left out.

### Round 3: the picture size (research agent, then measured)

- **Gemma 4 on llama.cpp** fits a picture to a token budget (patches of 16 px pooled
  3 × 3: one token per 48 × 48 px). It enlarges a small picture only up to its minimum.
- **Measured image tokens:** 160 × 120: 80; 640 × 480: 130; 768 × 576: 192; 960 × 720:
  300. 768 × 576 is an exact 48 px grid, so it passes through unchanged.
- **Detection at 4.8× (20 snapshots):** the box distances against the ToF: errors 9, 15,
  9, 15, 12, 4 cm before, 3, 5, 8, 8, 7, 1 cm after. Found now: the pouf in 115, the plant
  pot in 146. Lost: the chair in 87. The sofa in 192: 347 → 103 cm (ToF 109).
- **6× (960 × 720, 300 tokens) against 4.8×:** mean distance error against the ToF over
  the 8 objects it hits: raw 7.8 cm, 4.8× 4.8 cm, 6× 5.0 cm. Both find 38 objects in the
  20 pictures (raw 32), but not the same ones (6× found the pouf in 119, lost it in 128).
  4.8× kept: fewer tokens, no server flag.
- **Cropping:** gives the object more tokens but adds no pixels; it didn't help the box
  check. Not used for now; zoomed crops stay for matching, where they worked.
- **For Qwen VL later:** llama.cpp asks for `--image-min-tokens 1024` for its boxes.
- Sources: Gemma vision docs, the HF Gemma 4 processor, llama.cpp `tools/mtmd`
  (links in the CHANGELOG).

### Round 4: the first review's points tested

- **Odometry against corrected poses** for the box's fusion: odometry 2-9 cm, corrected
  3-10 cm. Agreement only (see phase 5), so it decides nothing.
- **Thin objects:** the office chair, 7 sightings, camera distances only: rays within
  0-15 cm of one point; single placements scatter 53 cm. Agreement only, and the chair
  rolls, so its sightings may span more than one place. With the ToF allowed, the wall
  behind pulled the point 31 cm: the ToF rule had to change (phase 2).

### Round 5: the expert review, and the lab saved

- A second fresh reviewer read the plan as an expert and wrote "How an expert would
  approach this". Its corrections to the log were taken: the fusion numbers are
  agreement, not accuracy; the direction's accuracy is not measured; detect runs are kept,
  not replaced.
- The useful scripts are now in `pc/robot/vlm_lab/` (README there): image tokens, detect
  at any size, match, fuse, `views_of_area`, the map picture for a model. The dead ends
  (the box fix, the line picker, the map pick) stay only in
  `recordings/object_tests_13dec/`.

### Round 6: draft 4

- Daniel (13 Dec): chair-like objects (one rectangle around all the legs) are the main
  case, not later; the plan must be enough for a fresh worker; the expert section is a
  second opinion only.
- Draft 4 adds the files, tables, algorithms with their numbers, prompts and tools,
  steps with "done when". `vlm_lab/prompts/check_draft.md` holds the old box-review
  prompt as a start for the check's prompt.

### Round 7: draft 5 (the MVP)

- A fresh reviewer went through draft 4 as a fresh worker would: storage, the page and
  linking would have made it guess (one run per snapshot is the table's key; the page
  would have corrected objects twice; re-linking undefined; no recipe for the enlarged
  picture in the server; "done when" not checkable; the dining chairs missing from the
  judging list). All taken in.
- It proposed the MVP: code-only linking worked out on read, nothing new stored, the
  tested point fit; judged against Daniel's drawing of 12 Dec. Taken in as the first
  version, waiting for Daniel's yes.

### Round 8: judged on the page

- Daniel (13 Dec): `room_outline_12dec.svg` is wrong in some details (the second plant,
  the second door); he judges the objects on the page. M4 changed to that; the drawing
  is only a rough first guess.

### Round 9: sizes as feedback (Daniel's questions)

- Already tested in round 1: the box check got the sizes its box implies, a typical size
  and the ToF. It used them for meaning ("too narrow for a table", "a 12 cm tall table is
  impossible", a shadow rejected), not to fix the box. Not measured: how much the facts
  helped against no facts (that run was stopped early).
- New, not tested: the two-distances question ("After the MVP", 1).

### Round 10: how every step ends

- Daniel asked whether the plan says to test and review every step before going on. It
  said so only once, in general. Now "For the fresh worker" says how every step ends
  (tests, a check on real data, a fresh reviewer, the docs) and that the next step waits;
  M2 and M3 got their "done when"; M4 waits for Daniel's verdict.

### Round 11: the MVP agreed

- Daniel (13 Dec): yes to the MVP; the plan committed. Next session: a fresh worker
  builds M1-M3 from this file.
