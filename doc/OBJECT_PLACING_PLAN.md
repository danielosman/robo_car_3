# Placing camera objects on the map — plan (13 Dec 2026)

Written so a fresh agent can build it from this file alone. **Built: the MVP (M1-M4) and
the fixes from Daniel's look (M5-M8), steps 1, 6a, 2, 3a and 4a, CHANGELOG 13 Dec.
Stopped before 3b: step 4a's goal (the dining table and 4 chairs) needs Daniel's choice
("Open for Daniel"). Next: the steps in "Next steps",
agreed by Daniel (13 Dec), in the order given there.** **To start a new session:** read this
file; Daniel answers "Open for Daniel" questions 1-3 first; then go on from step 3b. The plan before these steps (the
full design with its storage, worker, gate and fuse sections) is in
[archive/OBJECT_PLACING_PLAN_13dec_before_n.md](archive/OBJECT_PLACING_PLAN_13dec_before_n.md);
the research behind it in the CHANGELOG (13 Dec, "research log").

## What and why

- **What:** every object the camera finds becomes **one shape on the map, once**: one
  rectangle, or 2-3 joined for an L-shaped sofa; not one per sighting.
- **The shape covers the whole object.** A chair is one rectangle around all its legs
  and its base. A table is one rectangle around its legs and top.
- **Why:** the ToF sees chairs and tables only as a few scattered legs. Later, once
  Daniel is sure objects are placed right, the shapes may become obstacles. **Not in this
  plan:** obstacles (moves, gotos, `robot check`).

## For the fresh worker

- **Read first:** this file; AGENTS.md; README "How we work" and "Conventions";
  doc/OBJECTS_PLAN.md "The camera geometry"; doc/CAMERA_PARAMS.md "What we take as true";
  the code in `pc/robot/src/objects/` with its tests; `pc/robot/src/maps/cell_map.ts`;
  `pc/robot/vlm_lab/README.md`.
- **How every step ends. The next step starts only when all of these are done:**
  1. **Tests:** written first where they make sense; `npm test`, `npm run lint` and
     `npm run typecheck` in `pc/robot` green.
  2. **Checked on real data:** the step's "done when" on boot `5f73eb67` on the test
     server; the result in the CHANGELOG (numbers, what looked wrong); `robot objects
     195` saved as `objects_step<id>.json` (e.g. `objects_step1.json`) beside the
     others in `pc/robot/recordings/object_mvp_13dec/` and compared with the step
     before. **A page step stays under 0.5 s** (`/api/snapshots/<boot>/<n>/objects`
     once the boot's maps are built; 0.13 s after M8): measure it.
  3. **Reviewed:** a fresh reviewer subagent (AGENTS.md "Code review": it reads Daniel's
     guide itself and only reports). The main session fixes what it finds, runs 1 and 2
     again, and asks a fresh reviewer again if the fixes were large.
  4. **The docs:** CHANGELOG (what happened), ARCHITECTURE.md, README (how to use it),
     this file (only what is now and what is left). **Commit only when Daniel asks.**
  - **A check that fails:** fix it within the step. If it can't be fixed, or the fix
    would change the plan, stop and ask Daniel.
- **No robot needed.** A test server on a copy of the test data: `pc/robot/recordings/
  object_mvp_13dec/` (not in git: the database with only boot `5f73eb67`, every
  snapshot detected, its pictures, the `objects_*.json` of each step). Copy the folder
  (never use it in place), then in `pc/robot/`: `RECORDINGS=<the copy> ROBOT_PORT=4311
  PORT=8091 ANNOUNCE_TO=127.0.0.1 npm start`. The first `robot objects` of the boot
  takes ~35 s. Never start, stop or write to Daniel's own server or database.
  The copy has no model answers: run `robot objects_ask 195` on it first (11 questions,
  ~1 min) to get the state of step 4a (the answers of 13 Dec are in
  `object_mvp_13dec/ask_195.jsonl` to compare). Saved results: `objects_195.json` (M4),
  `objects_m5.json` … `objects_m8.json`, `objects_step1.json`, `objects_step2.json`,
  `objects_step4a.json`.
- **The model:** llama.cpp on http://127.0.0.1:8080 (Daniel starts it), `MODEL`
  `gemma-4-31b` (pc/robot/.env), thinking off, temperature 0.
- **Simple first** (DATA_FLOW_PLAN.md): a rare case returns an error, is counted or is
  ignored.

## Decided (Daniel, 13 Dec)

- One shape per real object, covering all its parts; chair-like objects first.
- Objects are placed by the PC's corrected pose (the outline maps' correction).
- Objects are worked out on read from what is stored (boxes, the model's answers), never
  stored themselves: a code change, a new correction or calibration moves them all.
- **Code measures and offers options, the model chooses.** Choices of meaning (which
  turn, same object or not, may two things overlap, which shape, which label) are the
  model's, from options code draws; no fixed rules of meaning in code. The model never
  gives a place or a number (except detect's boxes).
- **The ToF decides where nothing is:** no rectangle where the ToF has seen only free
  floor (a see-through chair is the exception while nothing better fits: step 2). An
  object is removed by the ToF, not by detect missing it: when the cells it stood on
  were seen free, recently and well; a chair whose legs the ToF never saw is not removed
  by that.
- A rectangle moves or turns only if that fits the ToF's cells better.
- Objects don't become obstacles until Daniel is sure they are placed right.
- How a step is judged: "The goal at snapshot 195", the page (Daniel), and Claude's look
  at the pictures and the model's answers. Not against `doc/room_outline_12dec.svg`.
- Each step's `robot objects 195` is kept as a file to compare (see "How every step
  ends").

## Words

- **Sighting:** one box in one snapshot's detect run (a `detections` row).
- **Object:** one real thing. It has one or more sightings.
- **Stand:** where the robot stood for a snapshot. Snapshots within 10 cm and 10° of each
  other are one stand: their pose errors are the same, so they count as one view.
- **Edge rays:** the directions from the camera through a box's left and right edges.
- **Wedge:** the floor between a box's edge rays, widened by 3° each side (the heading's
  doubt).
- **Option:** a rectangle (or layout) code offers for an object, with its ToF score.
- **The map frame:** the corrected pose's frame, as the page and the cell map use.

## The rules that run through everything

- **The model never gives numbers for places or boxes** (no "move it 12 cm"). Tested 13
  Dec: it named what was wrong with a box but rarely fixed it; it misread the cell map.
- **The model compares pictures well.** Same object or not: 8 of 9 right in the tests
  (a small sample). It may favour the first option shown: options are shuffled.
- **Directions are good, distances are not.** The box's edges give the direction; its
  bottom edge gives the distance only roughly (1 px is 5 cm at 1 m, 20 cm at 2 m).
- **Pictures go to the model enlarged 4.8× (768 × 576) by nearest neighbour,** overlays
  drawn after enlarging, 4 px wide (llama.cpp passes 768 × 576 through unchanged).

## How it works now (after step 4a)

- **Detect:** `robot detect n` (`objects/api.ts`, `session.ts`): the picture to the
  model (prompt version 7); boxes `[ymin, xmin, ymax, xmax]` on 0-1000 (`labels.ts`)
  saved in `detect_runs` and `detections` (`objects/db.ts`, schema in `store.ts`); a new
  run replaces the old. `robot detect_all [--from=n]`: every snapshot without a run.
- **A box on the floor** (`place.ts` `place()`): its front edge's middle, width and
  direction from its bottom edge; `size`: its width against the label's real size
  (`labels.ts` `TYPICAL_SIZE`): `too_small`, `too_big`, `ok`, `unknown` (cut).
- **Objects, on read** (`db.ts` `objectsAt`, `link.ts` `objectsOf`), in this order:
  1. The boot's boxes up to snapshot n, each pose corrected by the outline map's
     correction. Left out: doors, doorways, persons, animals; boxes over 2.5 m away
     (`left_out.far`).
  2. Each box 15 cm wide or more joins the object whose point it fits (the gate: its
     bearing within the box's edges, its range near the box's distance, never two boxes
     of one picture) or starts one. The point: the least-squares fit of the boxes'
     middle rays and distances, a stand counting once.
  3. Each narrower box (a leg) joins the object whose rectangle its ray passes through
     (`partOf`), never changing its point, size or label; else `left_out.narrow`.
  4. The model's stored answers join objects it called the same and set labels
     (`joinBySame`); pairs within 50 cm with no answer are open questions (`unasked`).
  5. The rectangle (`shapeOf`, wide boxes only): as wide as the boxes' median (at least
     the label's smallest), as deep as wide within the label's depth range, its front
     square to the mean view; sure when seen from two stands 20° apart.
  6. Fitted to the cell map (`fit.ts` `fitOf`): options turned, shifted, and for a
     see-through thing near and cut at the top also read with its front as its back;
     scored by occupied cells covered (in its wedges) less a tenth of the free ones; the
     camera's stays unless an option covers 2 more occupied cells. The best 4 options
     are kept for step 3b. `unconfirmed`: mostly free floor to the ToF.
  7. Misses (`missesOf`, from M8, to go in step 6b): later stands whose camera looked at
     the object's point (in view, 0.4-2.5 m, no blocked cell in between) and detect gave
     no box in its gate. Shown only ("missed 3×"); nothing is removed for it. Why real
     objects get misses: detect itself misses things (the dark plant against the window
     at 185-186), the object's point is off so its box falls outside the gate, something
     the cell map doesn't hold hides it (a table top, legs: 77), it is at the picture's
     edge or too near (29). It is a weak signal: that is why removal goes to the ToF.
- **Cell history** (`maps/cell_map.ts` `seenIn`): per column the last frame (sensor
  number) L1 was seen free, L1/L2 occupied, and `cleared`; kept by the PC's helper only.
- **The model's answers:** table `object_answers`; `robot objects_ask [n]` asks the open
  questions (`same.ts`, `same_prompt.md`, crops by `crop.ts`) and stores the answers.
  `robot objects` and the page never call the model.
- **Out:** `robot objects [n]` (per object `fit`, `cells`, `unconfirmed`, `unasked`,
  `missed`; `left_out`) and the page (`/api/snapshots/<boot>/<n>/objects`): the boxes on
  the picture (grey when `size` is off), one rectangle per object on the map (unfilled
  with "?" when unconfirmed, "missed 3×").
- **Tools:** `vlm_lab/free.ts 195` (free floor under each rectangle), `vlm_lab/match.ts`,
  `vlm_lab/py/overlay.py`.

## The problems now (at snapshot 195, after step 4a: 14 objects)

1. **The dining group is 1 "table"**; the truth is 1 table and 4 chairs: detect never
   gave a chair box there (question 1 in "Open for Daniel").
2. **Labels the model changed wrongly:** the office chair is "table" ("a table with legs
   and wheels").
3. **The cardboard box is still 2 objects:** box 2 and a copy (object 10, from 96, 105,
   131), 100 % on free floor; the model called the copy a cabinet, not the same.
4. **The plant pot is on 100 % free floor** (its 2 objects joined, the place still off).
5. **Turns are not checked:** the fit picks turns by the cells alone; the model hasn't
   seen them yet (step 3b).
6. **The L sofa is one 150 × 100 rectangle** (41 % free): step 5.
7. **No removal:** step 6b, with a stricter rule (question 2).
8. **Misses on real objects** (e.g. the "table"/office chair behind the robot at 195,
   missed 2×): shown only, a weak signal, to go in step 6b.

## The goal at snapshot 195

One object each, in the right place, size and turn: the dining table and the 4 chairs
under it, two on each side (5 objects); the cardboard box; the office chair; the pouf;
the plant pot; the L-shaped sofa (one object, 2 rectangles); the rest of the furniture
once each. No rectangle on floor the ToF saw free (solid things ≤ 40 % free floor by
`free.ts`). Each step reports how far it gets, against the step before.

## Next steps (agreed 13 Dec; the order chosen by the plan's review)

Ids are Daniel's numbers (steps 3 and 6 split in two). Order: **1, 6a, 2, 3a, 4a, 3b,
4b, 5, 6b.** Cell history before the fit (the fit scores "seen free, well"); the answer
store before the first question; joining before turning (turning 11 table pieces is
wasted).

### Step 1: clean boxes before linking: done (CHANGELOG 13 Dec, "Step 1")

- Boxes over 2.5 m don't link. Boxes under 15 cm only join an object whose rectangle
  holds them (`link.ts` `partOf`), never changing its point, size or label. 20 objects
  at 195 (from 33).
- **Moved to step 2:** a box cut at the top whose bottom edge may be the object's back
  (the robot under a table). ~30 top-cut boxes within 1.5 m are cabinets and shelves
  seen near, where that edge is the front: code can't tell, so step 2 offers both
  readings.

### Step 6a: a cell's history: done (CHANGELOG 13 Dec, "Step 6a")

- `maps/cell_map.ts` `seenIn(view)(x, y)` → `{ lastFree, lastOccupied, cleared }`: the
  last frames (the sensor's numbers; a snapshot's is `snapshots.tof_frame_no`) that
  judged the column well (q ≥ 0.3): L1 free; L1 or L2 occupied; cleared: each layer seen
  occupied was seen free after, in that layer. Kept by the PC's helper only (`cell_map_seen`, built with `-DCELL_MAP_SEEN`),
  ±12.8 m round the start.
- Found: a real object's cells are often seen free later (cabinet 9: 32 of 38); both
  plant objects have all of them. Step 6b's rule must allow for that (see there).

### Step 2: options from code, scored by the ToF: done (CHANGELOG 13 Dec, "Step 2")

- `objects/fit.ts` `fitOf`: options (turns, shifts, the "back" reading for a near
  top-cut box) scored by the cell map; the camera's rectangle changes only for 2 more
  occupied cells. `MapObject.fit` (the best), `options` (the best 4 distinct turns and
  readings, for 3b), `unconfirmed`.
- Solid things at 195: mean free floor 56 % → 45 %; 6 of 14 over 40 % (their causes are
  for 4a and 5).

### Step 3a: the model's answers, stored: done (CHANGELOG 13 Dec, "Steps 3a and 4a")

- Table `object_answers` (kind, key, answer JSON by meaning, reasons, note, model, prompt
  version, seconds, transcript, time); `db.ts` `saveAnswer`, `sameAnswersOf`. The read
  never calls the model; `robot objects_ask [n]` asks what is open and stores it.
- An answer holds while each of its sides' sightings belong to one object (so new boxes
  and joins keep it).

### Step 4a: same object or not, and the label: built, its goal not reached

- `link.ts` `joinBySame`, `same.ts`, `crop.ts`. Asked for each object and its nearest
  3 within 50 cm. (The plan's second trigger, "partial sightings", is not built.)
- At 195: 20 → 14 objects; the sofa and the plant pot one each. **But the dining group
  became one table:** detect never boxed a chair there, so the model joined the chair
  boxes ("table") into the table. See "Open for Daniel".

### Step 3b: the model picks the option (problem 5; question 2 of the table below)

- `place.ts` gets `project()`: a floor point (map frame) into the picture's pixels, for
  a pose (the reverse of `floorPoint`). Code draws each option's outline on the floor
  into the object's pictures: the 2 nearest sightings not cut at a side, from the most
  different view angles. Options marked A, B, C in a shuffled order (by the object's
  key), stored by meaning.
- **Done when:** the dining table and the sofa turned right on the page; object 30
  (under the table) read right; the answers looked at.

### Step 4b: may two objects overlap (question 4 of the table below)

- **When:** two objects' rectangles overlap. The model says yes (a chair under a table),
  no (side by side) or one object. No: step 2's score for the newer object gets a
  penalty for covering the other (it moves or turns away); one object: joined as 4a.
- **Done when:** the chairs under the table stay under it; no two solid things inside
  each other.

### Step 5: shapes of 2-3 rectangles (problem 6; question 5 of the table below)

- **When:** an object's best option still covers more free cells than occupied ones in
  its wedge while occupied cells lie outside it (the L sofa). Code offers layouts of two
  rectangles that don't overlap (an L either way, a straight pair), sized from the
  cells, scored as in step 2; the model picks from the pictures and a top view.
- **Done when:** the sofa as one L of 2 rectangles; nothing else split.

### Step 6b: removal by the ToF (problems 7, 8; M8's misses go; the rule: "Open for Daniel", question 2)

- An object is removed when it had occupied cells under it (its best option's), and all
  of those were later `cleared` (6a) after its last sighting. **To settle
  first (6a's data):** real things' cells are often seen free later (both plant objects
  at 195 have all theirs), so "after its last sighting" matters, and may not be enough:
  check on the data whether the plant would go; if so, propose to Daniel a stricter rule
  (e.g. seen free several times, or the cells seen free from near) before building it. An object
  without occupied cells (a chair whose legs the ToF never saw), or with cells 6a knows
  nothing of, is never removed this way.
- M8's `missesOf`, `missed` and "missed 3×" go.
- **Done when:** no real object of the goal's list removed at 195; a test where a box is
  carried away (its cells seen free later) removes it.

### After these

- **Question 6, two distances:** where the camera's and the ToF's distance disagree, the
  size at each; the model says which is possible.
- **Question 7, the check:** only if false boxes still do harm.
- Thinking on for the questions: test once the questions work.

## Questions to the model

Code gives pictures and numbers; the model answers by choosing or labelling. Every
question: a tool call (a wrong call goes back with what to fix, at most 3 times, as
`robot detect`); thinking off, temperature 0; stored in `object_answers` (3a) with its
prompt version and model. Prompt files `objects/<kind>_prompt.md`.

| # | question | when | input | output |
|---|---|---|---|---|
| 1 | What objects are in this picture? (detect, built) | every snapshot | the picture enlarged 4.8×; the system prompt (the camera, its height, the labels, "bottom edge where it meets the floor") | per object: label, box on 0-1000, confidence (the one question with numbers) |
| 2 | Which of these rectangles is the object? (3b) | an object has 2-4 distinct options | 2 of its pictures (nearest, uncut, most different angles) with the options' outlines on the floor, marked A, B, C (shuffled); the label, each option's size | A / B / C or none fits (then code's best); a reason (shape, edges' direction, where it touches the floor); a note |
| 3 | Are these the same object? (4a) | two objects could be one | each one's two best crops (zoomed, 35 % margin, enlarged to fit 768 × 576); their labels, sizes, how far apart code placed them | same or not; the label it sees; reasons (same shape, same parts, same size, different …); a note |
| 4 | Can these two overlap? (4b) | two rectangles overlap | a crop of each, labels and sizes, a top view of the overlap, the picture where both are seen together if any | yes, no, or one object; a note |
| 5 | Which layout is this object's shape? (5) | one rectangle fits badly | 2 of its pictures with each layout drawn in, marked A, B, C; the same layouts on a top view with the ToF's cells | A / B / C or none; a reason; a note |
| 6 | Which of two distances is possible? (after) | camera and ToF disagree | the picture with the box; the label; the size at each distance | camera, ToF, or neither |
| 7 | Is this box a real object? (after, maybe) | a new box | the picture with the box in red; label, confidence, implied and typical size, the ToF's readings in the box | keep / reject; a reason; a better label |

## What to watch (from an expert's second opinion, 13 Dec)

- The heading error is the biggest (up to 6.5°: 23 cm sideways at 2 m); sightings from
  one stand share it, so only views from different stands catch it.
- Rays from nearly the same direction meet anywhere along their line: a place is sure
  across only with views 20° or more apart.
- Agreeing is not being right: only a measured place says how far off it is.
- The model is not steady: it may favour the first option or lean to "same".
- Things move: the office chair and the plant pot roll.

## Open for Daniel

### Question 1: the dining chairs (stops the steps here)

- **The problem:** the truth round the dining table is 1 table and 4 chairs. Detect
  never gave a box labelled "chair" there: the chairs come as "table" boxes, often one
  box per leg. Step 4a then shows the model two "table" objects with legs, and it says
  "the same table". So the whole group became 1 object, not 5.
- **Why it matters:** a label is fixed only where the boxes come from. Joining (4a) can
  only put boxes together; it can't split one "table" box into chairs.
- **Proposed:** fix it at detect, tested small first:
  1. Pick ~8 snapshots that see the table and chairs (e.g. 17, 18, 20, 77, 78, 88, 194,
     195).
  2. Add one line to the detect prompt (prompt version 8): "Chairs pushed under or
     standing round a table are chairs: give each chair its own box, and the table
     one box for its top."
  3. Run detect on those 8 on the test copy; compare the boxes with prompt 7 (how many
     chairs, how many leg boxes).
  4. Only if it helps: `detect_all` again on the test copy, then `robot objects_ask
     195`, and see if the group comes out as 1 table and 4 chairs.
- **Not proposed:** telling the "same object?" question that tables have chairs round
  them: it would only stop the join; the chairs would still be called "table".

### Question 2: when may the ToF remove an object (step 6b)

- **The problem:** the plan's rule was "remove an object when all its occupied cells
  were later seen free". Step 6a's data shows this is too loose: real things' cells
  are often seen free later (the edge of a leg, the pose a little off). Both plant
  objects at 195 had all their occupied cells seen free later, so the plant pot would be
  removed though it is there.
- **Proposed:** a stricter rule, checked on the data before it is built:
  1. The helper also counts, per cell, how many good frames saw it free since it was
     last seen occupied (one more number per layer).
  2. An object is removed only when it had at least 3 occupied cells, and each of them
     was seen free at least 5 times since, all after the object's last sighting.
  3. Check on boot `5f73eb67`: no real object of the goal list is removed at any
     snapshot. If the plant still goes, raise the 5 or add "seen free from within 1 m".
- **Kept:** an object with no occupied cells (a chair whose legs the ToF never saw) is
  never removed this way.

### Question 3: the steps after this

- **Proposed:** once questions 1 and 2 are settled, go on in the plan's order: 3b (the
  model picks the rectangle's turn from pictures with the options drawn in), 4b (may two
  objects overlap), 5 (the L sofa as 2 rectangles), 6b (removal, by question 2's rule).

### Smaller open points

- **A tape-measured truth set:** 4-6 objects of boot `5f73eb67` measured from two walls
  would say how right a place is (the tests only show the rays agree).
- **A boot's mounting after a calibration:** nothing sets it now (objects use each boot's
  own copy).
- **Old runs:** `detect_all` skips a snapshot with any run, also an old raw-picture one.
