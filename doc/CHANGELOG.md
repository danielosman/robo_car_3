# Changelog

What happened, newest first: robot runs, results, what was tried, decided, kept or
dropped, and how things were fixed. Only history: how things are now is in
[ARCHITECTURE.md](ARCHITECTURE.md), what is left in [TODO.md](TODO.md). Links in
older entries point to the plans of their day, now in [archive/](archive/).

## 30 Dec 2026: the right wheels' fault of 24 Dec looked into; not found yet

- **24 Dec, 19:22-19:30:** five moves stopped, "right wheels not following". **30 Dec:** 14
  moves, all ok, nothing changed on the robot's firmware.
- **Found:** in the failed drives the right side pushed ahead of the left; it fits one right
  wheel not counting (motor, encoder or wiring). Which one isn't known.
- **Dropped:** "weak power, because the turns faded": good 15° turns fade the same way.
- **Built:** `picoB_bringup` runs one wheel alone up to full power (keys 1-4, `r` reverses).
  Not run on the robot yet.
- The data, what to test next and ideas for the firmware: [MOTOR_FAULT.md](MOTOR_FAULT.md).

## 24 Dec 2026: the light test: guard wakes on the light too

- **The run** (boot `189d6ae8`, the 13:36 build, which says 13:32:50: `main.c` wasn't
  recompiled; snapshots 1-55). The agent turned once around and drove 76 cm to (64, -41),
  facing the desk chair and the window side. The light guards: `light` only.
- **The INT signal works:** 2.48 readings a second (before: 1.8), no `OPT4048` error line.
- **What woke it:**

  | What | Lux before → after | Woke |
  |---|---|---|
  | Daniel walks behind the robot, daylight | ~65 | no |
  | Daniel walks close in front, daylight | 65.9 → 43.8 (-33 %) | yes; his legs in guard's own picture |
  | Daniel walks in front again | not measured | no (when he walked isn't sure) |
  | lamp on, daylight | 66.6 → 72 (+8 %) | no |
  | lamp off, curtains closed | 4.6 → 1.8 | yes |
  | lamp on, curtains closed | 1.4 → 4.2 | yes |
  | dark, nothing changes, 300 s | 1.6 | no |

- **Daylight alone** moved from 56 to 66 lux in under a minute (17 %); no guard ran then.
- **Kept:** the 30 %. **Not added:** waking on colour (Daniel's question). The passing person
  didn't change it (cie x 0.363 → 0.362); the lamp in daylight did a little (0.369 → 0.373).
- **A `steer` ends a guard:** `guard 600` (all sensors), 12 s later `steer r30`: the guard
  answered `stopped` at once, then the robot turned 31° (snapshot 48).
- **The ToF alone in the dark** (0.9 lux): `guard 900 tof` woke when Daniel walked past, there
  and back: 8 zones at 0.45 m, 15-18° right. He is in guard's own snapshot and the next 3;
  the last 2 show the empty room (snapshots 50-55). One wake: the guard ends at the first.
- **Left out** (Daniel: not needed): the lamp's 2nd and 3rd rounds, the check after a power
  off and on, and a guard of a whole hour (the longest so far: 10 minutes).

## 24 Dec 2026: guard on the robot: the ToF and the camera work; the light sensor's signal

- **The run** (boot `7eb9743a`, firmware of 12:57, snapshots 1-46). Daniel's room, the door
  closed, ~60 lux. The agent turned once around, drove ~1.7 m in three moves and chose the
  spot itself: (63, 12), facing the door (-129°) from ~1.3 m.
- **The guards:**

  | Time | Guard | What happened |
  |---|---|---|
  | 1:17 PM | 20 s, all | calm |
  | 1:18:23 | all | camera: 3 blocks on the door; the snapshot shows it closed |
  | 1:18:29 | all | camera: 99 blocks; the snapshot shows it closed |
  | ~1:18:40-1:19:13 | ToF | no wake; ended by a `snap` |
  | 1:20:03 | all | camera: 5, then 24 blocks; 0.6 s after the first the ToF: 22 zones, 0.95 m |
  | 1:20-1:30 | 600 s, all | calm: no wake in an empty room |
  | 1:30:51 | all + 5 snapshots | camera: 5 blocks; Daniel's legs from the 2nd extra picture on |
  | 1:32:06 | ToF + 5 snapshots | ToF: 4 zones, 1.08 m; Daniel in all 5 extra pictures |

- **The 1:18 wakes** were first taken for false ones. More likely they were Daniel's first walk
  in and out: the first was at the same place on the door as the two sure ones (10° right,
  15-16° up), and the second fits the door closing. Not proven: he didn't say when he walked,
  and the agent's gaps between guards were seconds long.
- **Learned:** one snapshot at the wake is too early (the door still closed). Cure, no code:
  5 snapshots right after the wake, in the same command.
- **The light sensor lost readings:** "no fresh coherent cycle for 3s" over 20 times. From the
  readings' numbers in the snapshots: 1.8 a second instead of 2.5; four older runs 1.9-2.1,
  so guard didn't cause it. The main loop asked every 100 ms for a reading that waits ~100 ms.
  A simple simulation of that gave gaps of at most 0.7 s, so the 3 s gaps aren't fully explained.
- **Changed (Daniel: wait for a signal instead):** the sensor's INT pin pulses when all four
  channels are ready; an interrupt notes it, the main loop reads once. Dropped: asking
  every 25 ms. Host tests, linters and build pass; they don't cover this driver.
- **Review** (fresh reviewer): no blocking bug. Fixed: the "no reading" line blamed the wire also
  when pulses came; the same reading could be handed out twice (a false edge), which could
  wake `guard light` on one flash; an old signal survived a new init. Left: the line
  repeats every 3 s; no host test for the driver. Noted: one free slot left for shared
  interrupt handlers.
- **Not flashed yet.** The light test: [GUARD.md](GUARD.md), "To do".

## 24 Dec 2026: guard: the robot waits for a change and takes a snapshot

- **Why:** guarding the presents under the Christmas tree. The robot wakes the agent; the
  agent looks at the snapshot and decides what to do.
- **Built:** `robot guard <s> [tof] [camera] [light]` (`guard.c`; `watch_sees()`; the
  light's change, new; the queue gives way to the next command; the CLI waits longer than
  5 minutes). The wire stays at version 8: the answer is a snap's.
- **Decided (Daniel):** guard only waits and takes a snapshot, the reaction is the
  agent's; the camera's and ToF's rules for movement stay as they are; no new field that
  names the sensor, the printout says it.
- **Review** (fresh reviewer). Fixed: a snapshot cut by WiFi kept a guard silent until its
  time was over (now "failed" 10 s after the robot's answer); a restarted server reused
  command numbers, so an old guard's answer could pass for a new command's (now each
  start begins at a random number); the queue giving up a lost guard wasn't tested.
- **Not run on the robot yet.** The decisions, the robot test and the Christmas run:
  [GUARD.md](GUARD.md).
- **The README split up** (Daniel: it held things that don't belong there), text unchanged:
  the robot tests to [ROBOT_TESTS.md](ROBOT_TESTS.md), the measured numbers to
  [MEASUREMENTS.md](MEASUREMENTS.md), the PCB bring-up to [BRINGUP.md](BRINGUP.md), the data
  sheets to [REFERENCES.md](REFERENCES.md).

## 13 Dec 2026: objects, steps 3a and 4a: the model's answers stored; same object or not

- **Built:**
  - A table `object_answers` (store.ts): kind, key, the answer as JSON by meaning, the
    reasons and note, model, prompt version, seconds, transcript, time. `db.ts`
    `saveAnswer`, `sameAnswersOf`.
  - `link.ts` `joinBySame`: joins the objects the model called the same and gives each
    object the label the model saw. A pair within 50 cm with no answer is a question
    (`Linked.questions`, the object `unasked`).
  - `same.ts` and `same_prompt.md`: each side's two views zoomed in (`crop.ts`, in TS,
    no Python), the tool `decide`.
  - `robot objects_ask [n]`: asks, stores, works the objects out again, until nothing is
    open.
  - The read never calls the model.
- **On the test data** (snapshot 195; 11 questions, ~5 s each, none failed; the answers in
  `ask_195.jsonl`, the objects in `objects_step4a.json`; a page step 0.14 s):

  | | step 2 | after the answers |
  |---|---|---|
  | objects | 20 | 14 |
  | the L sofa | 3 rectangles | 1 object (150 × 100) |
  | the plant pot | 2 objects | 1 (but 100 % free floor) |
  | the dining group | 3 "tables" and an "object" | 1 table (36 snapshots) |
  | the cardboard box | box 2 and its copy | the same: the copy now "cabinet" |

  - Right: the sofa's 3 rectangles and the plant's 2 objects were each called one thing.
    Cabinet 32/47 joined.
  - Wrong: the dining group became **one** table. The truth is a table and 4 chairs. The
    model saw "legs and underside of the same table structure" in each pair, and no box
    at 195 is a chair: detect never said chair there. Joining can't make 4 chairs from
    boxes that are all "table".
  - The office chair (old "cabinet" 4) is now "table" (the model: "a table with legs and
    wheels").
- **Review** (fresh reviewer): nothing blocked. Fixed:
  - An answer was keyed by every sighting of both objects, so one more box undid a join
    and asked again. Now an answer holds while each of its sides' sightings belong to
    one object; it keeps holding after new boxes and joins, and chained answers (A~B,
    A~C) join all three. New questions are keyed by wide boxes only.
  - `objects_ask` stops when the model server fails (it went on up to 100 times).
  - Label ties: settled by the boxes' own vote; answers read in a fixed order.
  - The model may only name labels code places (not person, animal, door, doorway).
  - Tests: the answer holds after a new sighting; a chain of three.

## 13 Dec 2026: objects, step 2: options from code, scored by the ToF

- **Built:** `objects/fit.ts` `fitOf` (replaces M7's `snapOf`, for every label): options
  for each object's rectangle (turns 0, 30, 45, 60, 90, 120, 135, 150° and along long
  walls; ±20 cm along, ±10 cm across the view in 5 cm steps; for a box cut at the top
  and nearer than 1.5 m also its bottom edge as the back), each scored by the cell map at
  the snapshot. `maps/cell_map.ts` `blockedIn` gained `free`; `db.ts` passes the outline
  map's walls of the band above L2 (the room's; a wall 1 m or longer also gives its
  direction). `robot objects`:
  `fit`, `cells`, `unconfirmed`; the page draws an unconfirmed one unfilled with "?".
- **Tuned on the data** (each a choice the plan didn't fix):
  - Free cells count wherever the rectangle lies; occupied cells only in the object's
    wedges. First both only in the wedges: options drifted out of the wedge, where free
    floor didn't count.
  - A free cell weighs 0.1 of an occupied one: at 1, half a table with 2 legs beat the
    whole table with 4.
  - An option replaces the camera's only with 2 or more occupied cells more: else boxes
    moved off free floor into the unknown, or sofas turned 60° to touch 2 stray cells.
  - A turn other than the camera's (0°) or along a long wall costs 1 cell; walls under
    1 m don't give turns (the outline map tags many short edges as walls).
- **On the test data** (snapshot 195, `objects_step2.json`; a page step 0.14 s):

  | | step 1 | step 2 |
  |---|---|---|
  | solid things, mean free floor (`free.ts`) | 56 % | 46 % |
  | solid things over 40 % free | 10 of 14 | 6 |
  | moved or turned | – | 18 of 20 |
  | unconfirmed | – | 2 |

  Over 40 % still: the box's copy (12, unconfirmed: step 4a), the two plant objects
  (15 unconfirmed, 18: one plant, step 4a), the L sofa's first rectangle (13: step 5), the cardboard box (2, 25 cm: 10 cm cells are coarse for it),
  cabinet 4 (49 %). Object 1 (the dining table, which the robot is under at 195) didn't
  take the "back" reading: its front-edge reading 20 cm further covers more legs.
- **Review** (fresh reviewer): nothing blocked; ~5 ms an object at worst. Fixed: walls
  were summed across the three bands by number (each band numbers its own) and L1/L2
  "walls" are often furniture faces, so a cabinet could lose its own front cells: now only
  the band above L2's walls. The options for the model always hold the camera's rectangle
  and only those within 2 of the best. The "back" reading only for things one can be
  under (not solid). The turn test checks the front edge's angle itself. Open: the model
  may pick an option the "2 more cells" rule passed by (the plan lets it judge).

## 13 Dec 2026: objects, step 6a: a cell's history

- **Built:** `picoA/app/cell_map.c` calls `cell_map_seen(layer, cx, cy, verdict, frame)`
  for each cell a frame judges with q ≥ 0.3 (`ERASE_Q`), only when built with
  `-DCELL_MAP_SEEN`: the PC's helper only; the robot's build is unchanged (`frame_q`
  now computes the frame's q in one place). The helper keeps per column the last frame
  (the sensor's number) L1 and L2 were seen free and occupied, for ±12.8 m round the
  start, cleared with the map; request 'S'. `maps/cell_map.ts`: the view carries it,
  `seenIn(view)(x, y)` gives `{ lastFree (L1), lastOccupied (L1 or L2) }`. Tests: a wall
  seen, then seen through (free later); a weak reading at 2.5 m doesn't count (fails
  without the q check). Not built: `blockedIn`'s free part (step 2 needs it, it comes
  there); how often a cell flips (only the last of each is kept).
- **On the test data** (snapshot 195, frame 14668; objects of step 1; cells: those under
  each rectangle; "free later": occupied cells seen free after they were last seen
  occupied; "ago": in frames):

  | id | label | cells | occupied | free later | never seen | last seen well, ago | last sighting, ago |
  |---|---|---|---|---|---|---|---|
  | 1 | table | 50 | 44 | 37 | 0 | 38 | 0 |
  | 2 | box | 15 | 15 | 13 | 0 | 38 | 93 |
  | 3 | shelf | 40 | 37 | 18 | 0 | 3623 | 3718 |
  | 4 | cabinet | 36 | 29 | 17 | 0 | 630 | 745 |
  | 9 | cabinet | 43 | 38 | 32 | 0 | 7889 | 8543 |
  | 12 | box (the copy) | 25 | 1 | 1 | 0 | 0 | 3957 |
  | 13 | sofa | 178 | 76 | 41 | 24 | 3737 | 3791 |
  | 15 | plant | 25 | 5 | 5 | 0 | 3732 | 3755 |
  | 18 | plant | 16 | 1 | 1 | 4 | 4684 | 3755 |
  | 19 | object | 16 | 16 | 10 | 0 | 218 | 236 |

- **What it says:** real things' cells are often seen free after being seen occupied
  (legs, edges, the pose's error moving a cell's verdict): under cabinet 9, 32 of 38.
  Both plant objects have every occupied cell seen free later: the plan's removal rule
  ("all occupied cells later seen free") would remove the plant pot. Most objects' cells
  were last judged long before 195 (the ToF looks at a place only while the robot is
  near). A page step stays 0.12 s (the history adds ~20 kB to the view).
- **Review** (fresh reviewer): nothing blocked. `lastFree` (L1) and `lastOccupied` (L1
  or L2) compared different layers: an overhang (L2 occupied over free L1) looked
  "seen free later". Fixed: `cleared`, true only when each layer seen occupied was seen
  free after in that same layer; a test with hand-made answers. The `Seen` comment says
  the frame numbers are the sensor's (a snapshot's is `snapshots.tof_frame_no`, not its
  message number). The "free later" counts above are by L1 only: step 6b counts again
  with `cleared`.

## 13 Dec 2026: objects, step 1: clean boxes before linking

- **Built** (`objects/link.ts` `objectsOf`): a box over 2.5 m away never links (`left_out.far`);
  a box under 15 cm never starts an object: after the wider boxes, it joins the object
  whose rectangle holds its floor point (`partOf`; also from that object's own picture),
  else is left out (`left_out.narrow`). A narrow box counts in sightings, stands and
  misses, not in the point, size or label. Far boxes no longer count as seeing anything
  for misses. `robot objects` says `left_out`.
- **Not built, moved to step 2:** "a top-cut box near: its bottom edge is the back". The
  data has ~75 top-cut boxes within 1.5 m; ~30 are cabinets and shelves seen near, where
  that edge is the front. The box at 194-195 (the table seen from under it, object 30)
  now joins the dining table anyway.
- **Review** (fresh reviewer): narrow boxes joined like wide ones, so 3 leg boxes turned
  a 1.2 m table into a 6 cm "object" at another point; and legs from the table's own
  picture were turned away by the one-picture rule and counted as left out. Fixed (the
  `narrow` flag, `partOf`), with a test that fails without the fix. Also: the empty
  result has one owner (`NOTHING_LINKED`), the help says far is 2.5-5 m. A second
  review: a leg box from a new stand still turned the table 82° and made it sure (the
  view and stands took every box), and `partOf`'s circle sat on the wrong side when the
  leg was seen from behind. Fixed: one owner of the rectangle (`shapeOf`, wide boxes
  only); a leg joins when its ray passes through that rectangle grown 10 cm; tests for
  legs seen from the side and from behind, and one 60 cm beside.
- **On the test data** (snapshot 195, `objects_step1.json`; a page step 0.12 s):

  | | M8 | step 1 |
  |---|---|---|
  | objects | 33 | 20 |
  | sure | 25 | 16 |
  | under 15 cm | 8 | 0 |
  | boxes in several gates | 128 | 31 |
  | left out: far / narrow | – | 65 / 14 |

  Object 30 (100 % free floor) is gone. Still wrong: the copy of the cardboard box
  (object 12, 100 % free, from 96, 105, 131); the dining group is 3 "tables" (1,
  10, 16) and an "object" (11); the plant pot is 2 objects (15, 18); 3 sofa rectangles.

## 13 Dec 2026: Daniel's look after M8 (doc/OBJECT_PLACING_PLAN.md)

- **Misses dropped as a way to remove objects:** "missed" meant the camera looked at the
  spot and detect drew no box there; detect fails too often for that (185-186: the
  plant is there, dark against the window). Remove by the ToF instead: all cells under
  the rectangle free, and all seen recently and well (thin chair legs are easy to miss).
- **Never place a rectangle on free floor:** the "shelf" at 195 is the dining table the
  robot stands under, put 1.15 m out on open floor.
- **Same object or not:** partial views from several places are one object; the model
  decides from several views. Which labels may overlap (a chair under a table, never a
  sofa in a sofa): asked too.
- **Fit to the ToF:** move or turn a rectangle only if it covers the occupied cells
  better (no big move onto 2 cells); turn it to fit them (a known algorithm).
- **Shapes:** the L-shaped sofa as two rectangles side by side; when growing one would
  take in mostly free cells, start a second; the model picks among a few layouts.
- **Questions:** does the map know how fresh a cell is (no: it keeps each cell's best
  measurement only; the PC could work out each cell's history from the stored frames);
  why the middle table is ~11 rectangles (chairs called table, a box per leg, thin
  things kept apart by the gate since M6, placed from under the table onto free floor).
- **Result:** the plan's "The problems now" and "Next steps", for his yes.
- **Review of them** (a fresh reviewer, reading the code and the data): object 30 is also
  a wrong link (a far box at 131 through the wide gate) and its box is cut at the top,
  so its far legs became its front; 8 of 33 objects are 5-12 cm "object" slivers that M5
  calls `ok`; every table is widened to 60 × 60; chairs' legs are often not blocked
  cells, so "occupied cells needed" would hide chairs; a cell also changes after 3 good
  frames, and the tiles keep no confidence. The minimum-area rectangle is the wrong fit
  (it ignores free cells and the label's size): a grid search with a score instead. Added
  N0 (three code rules first), N2's "confirmed" merged into the fit, N5 deferred, the
  overlap rule a fixed table, not the model.
- **Daniel on that:** no fixed rules about what may overlap (the model decides such
  things case by case); no "deferred until obstacles" (objects aren't obstacles until he
  is sure of their places); his idea: code offers a few turns of a rectangle that fit
  the box (0°, 45°), the model picks the one it sees. The truth: one table with 4
  chairs under it, two on each side. The next steps rewritten as 1-6 around "code
  offers, the model picks", with a goal at snapshot 195.
- **The questions to the model** listed (input, output, when) and put in the plan.
- **The whole plan reviewed** (a fresh reviewer): the model's answers had no place to
  live (objects are worked out on read, so the read can't ask the model): a table
  `object_answers` and `robot objects_ask` added (step 3a). Old sections (storage of
  objects, the worker, the old steps, the fuse, detect misses as removal) contradicted
  Daniel's decisions: the plan rewritten, the old one kept in
  `archive/OBJECT_PLACING_PLAN_13dec_before_n.md`. Numbers added (15 cm, 2.5 m, top-cut
  under 1 m, the fit's turns and shifts, 80 % free), the label vote added to "same
  object", steps 3 and 6 split, the order 1, 6a, 2, 3a, 4a, 3b, 4b, 5, 6b; a page step
  stays under 0.5 s.

## 13 Dec 2026: M5-M8, fixes from M4 (doc/OBJECT_PLACING_PLAN.md)

Checked on the test data (boot `5f73eb67`, a copy of `pc/robot/recordings/object_mvp_13dec/`
on a test server); each step's `robot objects 195` saved there as `objects_<step>.json`.

- **M8, misses counted and shown:** `link.ts` `missesOf`: per object, the stands whose
  camera, in a later snapshot detect ran on (ok), saw its unmoved point (in view less 5°
  each side, 0.4-2.5 m, no blocked cell on the line of sight by the cell map at n) and had
  no box in its gate. `db.ts` `looksUpTo` gives those snapshots (with or without boxes).
  `robot objects`: `missed`, `missed_since_seen`, `last_seen`; the page: "missed 3×"
  beside an object missed from 2 or more stands. Nothing removed. A page step 0.12-0.14 s.
  - **On the data** (`objects_m8.json`, objects as at M7):

    | object | seen stands | missed | since last seen | last seen |
    |---|---|---|---|---|
    | 31 object, maybe (one box, 137) | 1 | 3 | 3 | 137 |
    | 29 object, maybe (one box, 123) | 1 | 1 | 1 | 123 |
    | 32 object, maybe (one box, 148) | 1 | 1 | 1 | 148 |
    | 16 cabinet | 2 | 4 | 0 | 173 |
    | 9 shelf | 12 | 2 | 0 | 107 |
    | 10 table | 12 | 2 | 0 | 171 |
    | 28 object | 13 | 2 | 0 | 190 |
    | 2 sofa, 11 box, 15 table, 19 object | 4-13 | 1 | 0 | |
    | the other 21 (the office chair, cabinet 8, among them) | 1-15 | 0 | 0 | |

  - **Why so few** (the plan's rough count said 4-6 per real object): of the later views
    of each object, 4215 had it out of view, 127 too far, 1 too near, 50 hidden by a
    blocked cell, 48 had another box in its (wide) gate, 16 were misses. The office chair
    had no clean miss: 6 views had another box in its gate.
  - **Missed views looked at:** 96, the cardboard box's second copy: the box was found,
    but joined the first copy (a right miss of a duplicate). 77, a table 1.7 m away: a
    nearer table's legs fill the picture; the ToF doesn't mark thin legs as blocked. 29
    and 30, the shelf at 0.40 m: the camera sees only part of it, detect finds nothing.
  - **Review:** fixed: a solid object moved nearer by M7 was hidden by its own ToF cells
    on the line of sight, so it could never be missed (the line now ends 0.2 m short of
    its moved front; cabinet 16 went from 0 to 4 missed stands); tests for the 0.4 and
    2.5 m edges and for cells at the point itself; a test that a later ok run with no box
    is a miss and a failed run isn't (db.test.ts). Left as they are: a stand can be both
    seen and missed (a flaky stand); only placed boxes stop a miss (a person boxed in
    front of a chair still counts as a miss of the chair).
- **M7, solid things sit on the ToF's hits:** `link.ts` `snapOf`: a box, cabinet, shelf,
  sofa or plant moves along its mean view onto the PC's cell map at the snapshot (blocked
  and overhang cells across its width, within 20 cm of its front edge; with 2 or more,
  the median of those within 10 cm of the nearest). The gate keeps the unmoved point.
  `maps/cell_map.ts` `blockedIn` reads the map's window and tiles; `objectsAt` and
  `pageObjects` take the cell maps. `robot objects` gives `tof` per solid object.
  - **On the data** (`objects_m7.json`; linking unchanged, 33 objects):

    | object | move | free floor (M6 → M7) | why it stays high |
    |---|---|---|---|
    | box 11 (cardboard) | 16 cm nearer | 75 → 45 % | the rest is off sideways |
    | box 3 (cardboard) | 1 cm nearer | 76 → 76 % | off sideways ~10-15 cm; the snap never moves sideways |
    | cabinet 16 | 15 cm nearer | 33 → 40 % | |
    | cabinet 6 | 4 cm further | 56 → 58 % | |
    | cabinet 8 | 0 | 87 → 87 % | it is the office chair called cabinet: sits on its base |
    | cabinet 24, 33 | 3 nearer, 4 further | 25 → 27 %, 15 → 14 % | |
    | shelf 9 | none | 94 % | no cell within 20 cm (as the plan said) |
    | shelf 25 | 2 cm nearer | 90 → 88 % | |
    | shelf 30 | none | 100 % | over open floor at 131, 194-195: likely false |
    | plant 27 (the pot) | 8 cm nearer | 62 → 66 % | 75 cm wide (the leaves); the pot is ~30 cm at one side |
    | sofa 2 | 18 cm nearer | 21 → 33 % | moved onto 2+ cells at one end |
    | sofa 4 | 4 cm nearer | 62 → 62 % | |

    Under 40 %: box 11 nearly, cabinets 16, 24, 33. No object pulled onto a wall (the
    big moves are all nearer the cameras; looked at on the page). The front edge lands
    on a cell's centre, so up to ~5 cm behind the ToF's hit.
  - **Review:** no bug; every high number above follows the rule. Fixed: the cell size
    was known in both `link.ts` and `cell_map.ts` (now `blockedIn` gives the blocked
    cells' centres near a point); a test that cells behind push a box further; "moved 0
    cm" without "nearer". Open for Daniel: 2 cells at one end are enough to move a 150
    cm sofa.
- **M6, depth from what was seen:** `link.ts` `sizeOf`: the rectangle's width (the boxes'
  median, at least the label's smallest) and a depth as large, within the label's depth
  range; the gate uses the same depth. `labels.ts` `DEPTH_M` and `place.ts`'s one-box
  rectangle (`kind`, `depth`, `corners`) gone: `place()` gives the front edge (its middle
  as `cx`, `cy`).
  - **On the data** (`objects_m6.json`, `free.ts 195`): the cardboard box's two objects
    20 × 45 → 25 × 25 cm and 21 × 45 → 17 × 17 cm; free floor under them 846 → 475 cm²
    and 690 → 217 cm² (in % 94 → 76 and 73 → 76: the smaller rectangle sits as far
    off the ToF's hits as before: M7's job). Thin "objects" 5-7 × 53 → 5-6 cm square.
    Free floor under all rectangles 6.14 → 5.68 m². **Objects 30 → 33:** the gate's
    depth term is now small for thin things, so a few split: the 7 × 53 cm "object"
    (legs joined by a depth that wasn't there) into three; a table's leg boxes at 78
    (5-9 cm) apart from the table; a cabinet's boxes at 178-179, cut at the picture's
    side (14 and 30 cm wide: only "at least"), into their own object; the table at
    131-195 now a shelf of its own. Still two cardboard boxes.
  - **Review:** no bug; the splits follow the plan's rule. Fixed: a test that the gate
    uses the new depth (a thin thing 55 cm further is new, a 60 cm one joins); a line in
    the vlm_lab README (its `cx`, `cy` changed meaning). Left for Daniel: boxes cut at
    the side count in the median width, so they shrink the depth and the gate (the
    cabinet at 178-179).
- **M5, the box's size, shown:** `place.ts` `place()` gives each box its `size`: its width
  against its label's (`too_small` under half the smallest, `too_big` over twice the
  largest, `unknown` when not on the floor or cut at a side). In `robot detect`,
  `robot objects` (`width` in cm and `size` per box) and on the page (the width after the
  label; grey when too small or too big). Nothing left out.
  - **On the data:** 174's doorway 21 cm and 191's 20 cm: both `too_small`, grey on the
    page. Objects unchanged from M4 (`objects_m5.json` = `objects_195.json`).
    All 298 boxes:

    | label | ok | too_small | too_big | unknown |
    |---|---|---|---|---|
    | box | 11 | 0 | 0 | 5 |
    | cabinet | 26 | 3 | 0 | 17 |
    | chair | 6 | 4 | 0 | 5 |
    | door | 13 | 2 | 1 | 5 |
    | doorway | 6 | 18 | 1 | 5 |
    | object | 40 | 1 | 0 | 14 |
    | person | 0 | 2 | 0 | 0 |
    | plant | 12 | 0 | 0 | 5 |
    | shelf | 15 | 0 | 0 | 7 |
    | sofa | 4 | 2 | 0 | 19 |
    | table | 13 | 19 | 0 | 17 |
    | all | 146 | 51 | 2 | 99 |

    Most `too_small` are table legs (19) and doorways (18 of 30: most "doorways" are
    false or partial). `too_big`: a 209 cm door (52), a 185 cm doorway (96).
  - **Review:** no design finding. Fixed: the words said "at least" also for a box cut
    at the bottom (there the width is at most); no test checked that `width` and
    `size` reach the page (db.test.ts now does); a help line too long. The page's
    label text is now kept inside the picture (it ran off the right edge).

## 13 Dec 2026: M4, Daniel's look at the objects (doc/OBJECT_PLACING_PLAN.md)

- **Daniel on the test page:** good for an MVP. Wrong: several rectangles for the dining
  table; a doorway in 191 that is a false box (a doorway there is much bigger than the
  box), and in 174 one beside the real door, ~20 cm wide; in 181-182 a second object over
  the chair. Worst for later obstacles: false objects, and rectangles over free floor.
  His ideas: give the model the box's real size; don't keep objects apart by their names.
- **Looked at in the data:** the names never kept boxes apart (linking is by place); 181's
  two boxes for one chair became two objects by the "two boxes of one picture" rule. The
  model never said chair round the dining table (8 "table" objects). Free floor under
  each rectangle (`vlm_lab/free.ts 195`): chairs and tables 75-94 % (as expected: legs
  only); but the cardboard box 94 % and 73 % (its two copies 15 and 36 cm from the ToF's
  hits, drawn 45 cm deep for a ~25 cm box), the shelf 96 %. One-stand objects are mostly
  unknown floor or 5 cm slivers.
- **Agreed:** fixes before "After the MVP"; free floor alone never deletes an object.
  The test data kept in `pc/robot/recordings/object_mvp_13dec/` (not in git).
- **The plan's fixes, reviewed by a fresh reviewer** (who ran the rules over every box of
  the boot): dropping boxes whose width can't be their label's would have dropped 48
  (table 18, object 21, chair 4, cabinet 3, sofa 2), mostly 3-12 cm chair and table legs,
  and the pouf called sofa (55 cm): so the size is now only shown (M5). "Two boxes on one
  object" joined only one pair in the boot (a plant and a table at 2.7 m) and not 181's
  (side by side, not overlapping): dropped; 181's 4 cm sliver is a leg box, made small by
  depth from width (M6). The ToF snap moves only along the view (a grown rectangle took
  in wall cells). A second reviewer: with the ±20 cm band, wide objects (sofas, a
  cabinet) have cells all across it, so the snap takes the nearest face's median, not
  the nearest cell; and a rough miss count showed real objects missed from 4-6 stands
  (only 1 of 30 objects would go by the first rule, a rolled chair never), so M8 now
  counts and shows misses, and the "gone" rule is chosen from those counts with Daniel.
  Result: M5-M8 (size shown, depth from width, solid things onto the ToF, misses). The
  research log moved here from the plan.

## 13 Dec 2026: objects on the map, the MVP's M1-M3 (doc/OBJECT_PLACING_PLAN.md)

- **M1, detect on the enlarged picture:** Gemma gets the picture enlarged 4.8× (768 ×
  576, nearest neighbour, `session.ts` `enlarged()`, done inside `detectObjects`); Qwen
  the raw one. Prompt version 7 (same text). New `robot detect_all [--from=n]`: every
  snapshot of the newest boot without a run, thinking off, one JSON line each as it ends
  (a new `StreamedAnswer` in the command API, so the CLI never waits minutes for its
  first byte), then the sum.
  - **On boot `5f73eb67`** (test server, a copy of the database with only that boot):
    195 snapshots, 298 boxes, about 8 s a snapshot (~20 min in all). 2 failed (the model
    server timed out after 5 min, 158 and 160); `detect_all` again ran just those.
  - **The 20 test snapshots:** 39 boxes (13 Dec's test: 38). The camera against the ToF
    where it hits the box or the pouf: 2: 94/95 cm, 105: 52/56, 112: 94/89, 132: 83/90,
    172: 95/102, 101: 96/92, 104: 49/56, 118: 63/61: **4.6 cm** on average (goal ~6).
    The pouf is called box, sofa and cabinet; the plant pot object.
  - **Review:** one unexpected error (a missing picture file) stopped the whole batch,
    and no test checked that Gemma really gets the enlarged picture. Fixed: every error
    is counted as a failed snapshot; the session enlarges, and a test checks the
    picture sent (768 × 576 for Gemma, 160 × 120 for Qwen). Left: `detect_all` skips any
    snapshot with a run, also an old raw-picture one (fine for this boot: it had none).
- **M2, objects from boxes:** `objects/link.ts` `objectsOf`, pure, with tests (a chair
  seen from 3 stands with 2° and 10 cm pose error within 10 cm: 2.4 cm; two boxes of one
  picture never join; a box 1 m aside starts a new object; a stand of 5 counts as one of
  1). `labels.ts` `TYPICAL_SIZE`. Two choices beyond the plan's words: the gate's depth
  is the rectangle's (the middle of `TYPICAL_SIZE`), not `DEPTH_M`; the mean viewing
  direction weighs each camera by its stand, so a stand counts once there too.
  - **Review:** a box cut by the picture's bottom (`cut_off`) used its "at most"
    distance as a true one. Fixed: it counts only when the object would be further. The
    tests now also cover stands' 10 cm / 10° limits, the label vote and the cut box.
    Left: `DEPTH_M` (place.ts) and `TYPICAL_SIZE` disagree (box 30 / 45 cm deep,
    object 20 / 52 cm); the file name sits beside `src/link.ts`.
  - **On boot `5f73eb67` at snapshot 195:** 30 objects from 240 placed boxes (58 left
    out: doors, persons, not on the floor): table 8, object 11, cabinet 5, sofa 2, box 2,
    shelf 1, plant 1; 24 sure, 6 maybe. **131 boxes had several objects in their gate**:
    the gate is wide for far boxes (the distance doubt is 0.1 × d², 3 doubts: 2.7 m at
    3 m).
  - **The judging list:** the cardboard box: 2 objects, 36 cm apart (7 and 9 boxes); the
    office chair: 2 (an "object" and a "cabinet", ~22 cm apart); the pouf: 1 (called
    sofa, so drawn 150 cm wide); the plant pot: 1. Round the dining table: 8 "table"
    objects; no box was ever called chair.
- **M3, show them:** objects are worked out on every read (`db.ts` `objectsAt`, the
  boot's boxes up to the snapshot, each pose raw odometry corrected by the outline map's
  correction then); nothing about them is stored. `map_objects`, `object_detections`,
  `place_again.ts` and `npm run place-objects` are gone. `robot objects [n]` gives the
  snapshot's run and boxes, the objects (id, label, centre, size, angle, sure or
  maybe, stands, snapshots), the count per label and `several_in_gate`. The page draws
  one rectangle per object as it comes (no second correction), dashed if maybe.
  - **Review:** the page drew no boxes on the picture (it read the old fields), and
    each step took ~4 s (one correction lookup per box). Fixed: boxes read from `bbox`;
    one outline map read per request (0.07 s a step now; the first read of a boot ~35 s,
    the map's build); the page shows the snapshot first and the objects when they come.
    A test checks two snapshots' boxes joined and the correction applied once.
  - **Checked on the test server:** the page at 195 and 105 (screenshots): one
    rectangle per object, the boxes on the picture; `robot detect`, `detect_save` and
    the help texts work.
  - **Left:** with `place-objects --from-file` gone, nothing gives a boot today's
    `mounting.json` after a calibration.

## 13 Dec 2026: the object placing plan agreed (MVP)

- `doc/OBJECT_PLACING_PLAN.md`: one rectangle per real object on the map (a chair round
  all its legs), built from the camera's boxes. Two fresh reviews (an expert's view, kept
  as a second opinion; a fresh-worker read that found 12 gaps, all fixed) and an MVP
  proposed by the second: detect on the enlarged picture for a whole boot, objects joined
  and placed by code on read, nothing new stored. Daniel: yes to the MVP; he judges it on
  the page (not against `room_outline_12dec.svg`, wrong in some details).
- `pc/robot/vlm_lab/`: the test scripts kept (image tokens, detect at any size, match,
  fuse, views_of_area, the map drawn for a model), with a README.
- The tests' raw results and the dead-end scripts: `pc/robot/recordings/object_tests_13dec/`
  (not in git).

## 13 Dec 2026: the object placing plan's research log (moved from the plan)

Written during the planning (13 Dec), moved here when the plan was agreed. Scripts,
prompts, results and pictures: `pc/robot/recordings/object_tests_13dec/` (not in git).
Full numbers: the entry below, "tests for placing objects once".

**Round 1: the phases tried on Gemma 4 31B, thinking off**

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

**Round 2: `views_of_area` by code**

- The snapshots whose camera saw the box's fused place: 10, the box in every one; 2 of
  them (13, 96) never run through detect; 5 views blocked by the table's legs left out.

**Round 3: the picture size (research agent, then measured)**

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

**Round 4: the first review's points tested**

- **Odometry against corrected poses** for the box's fusion: odometry 2-9 cm, corrected
  3-10 cm. Agreement only (see phase 5), so it decides nothing.
- **Thin objects:** the office chair, 7 sightings, camera distances only: rays within
  0-15 cm of one point; single placements scatter 53 cm. Agreement only, and the chair
  rolls, so its sightings may span more than one place. With the ToF allowed, the wall
  behind pulled the point 31 cm: the ToF rule had to change (phase 2).

**Round 5: the expert review, and the lab saved**

- A second fresh reviewer read the plan as an expert and wrote "How an expert would
  approach this". Its corrections to the log were taken: the fusion numbers are
  agreement, not accuracy; the direction's accuracy is not measured; detect runs are kept,
  not replaced.
- The useful scripts are now in `pc/robot/vlm_lab/` (README there): image tokens, detect
  at any size, match, fuse, `views_of_area`, the map picture for a model. The dead ends
  (the box fix, the line picker, the map pick) stay only in
  `recordings/object_tests_13dec/`.

**Round 6: draft 4**

- Daniel (13 Dec): chair-like objects (one rectangle around all the legs) are the main
  case, not later; the plan must be enough for a fresh worker; the expert section is a
  second opinion only.
- Draft 4 adds the files, tables, algorithms with their numbers, prompts and tools,
  steps with "done when". `vlm_lab/prompts/check_draft.md` holds the old box-review
  prompt as a start for the check's prompt.

**Round 7: draft 5 (the MVP)**

- A fresh reviewer went through draft 4 as a fresh worker would: storage, the page and
  linking would have made it guess (one run per snapshot is the table's key; the page
  would have corrected objects twice; re-linking undefined; no recipe for the enlarged
  picture in the server; "done when" not checkable; the dining chairs missing from the
  judging list). All taken in.
- It proposed the MVP: code-only linking worked out on read, nothing new stored, the
  tested point fit; judged against Daniel's drawing of 12 Dec. Taken in as the first
  version, waiting for Daniel's yes.

**Round 8: judged on the page**

- Daniel (13 Dec): `room_outline_12dec.svg` is wrong in some details (the second plant,
  the second door); he judges the objects on the page. M4 changed to that; the drawing
  is only a rough first guess.

**Round 9: sizes as feedback (Daniel's questions)**

- Already tested in round 1: the box check got the sizes its box implies, a typical size
  and the ToF. It used them for meaning ("too narrow for a table", "a 12 cm tall table is
  impossible", a shadow rejected), not to fix the box. Not measured: how much the facts
  helped against no facts (that run was stopped early).
- New, not tested: the two-distances question ("After the MVP", 1).

**Round 10: how every step ends**

- Daniel asked whether the plan says to test and review every step before going on. It
  said so only once, in general. Now "For the fresh worker" says how every step ends
  (tests, a check on real data, a fresh reviewer, the docs) and that the next step waits;
  M2 and M3 got their "done when"; M4 waits for Daniel's verdict.

**Round 11: the MVP agreed**

- Daniel (13 Dec): yes to the MVP; the plan committed. Next session: a fresh worker
  builds M1-M3 from this file.

## 13 Dec 2026: tests for placing objects once (doc/OBJECT_PLACING_PLAN.md)

- **How:** boot `5f73eb67` (195 snapshots) on a test server with a copy of the database;
  Gemma 4 31B on llama.cpp, thinking off, temperature 0; the PC's corrected poses.
  Scratch scripts, not kept.
- **Detect and place as built (49 snapshots):** 2-6 s a picture. The pouf was called
  box, cabinet, sofa and object; the office chair often table. Missed: the pouf in 115
  and 119, the plant pot in 146. Many bottom edges sit on the horizon (2-3 m, useless).
  Drawn on the map, each object's sightings scatter: the box's within ~30 cm, far ones by
  a metre or more.
- **Sizes catch wrong labels:** the box in 112 is 36 cm tall by the camera: the pouf
  (35.5 cm measured in October). The cardboard box comes out 10-15 cm tall everywhere.
- **The camera against the ToF** where the ToF hits the object: 105: 55/56 cm; 112:
  104/89; 132: 81/90; 172: 87/102; 2: 86/95.
- **The model checks its own box (37 boxes):** it says "fix" for 26, but changes only 7
  boxes; their distance against the ToF: 3 better, 1 worse. A zoomed crop instead of the
  whole picture: 1 better, 2 worse. It keeps boxes the ToF contradicts ("the sensor
  confirms", 104 against 89 cm). It names wrong labels well ("too narrow for a table").
  The ToF in the box columns misleads it when something stands in front (the box before
  the sofa in 2: "not a sofa").
- **The bottom edge as numbered lines (14 boxes):** model's, ToF's, picture edges. Where
  the lines are 2-3 px apart its pick looks like chance; far apart it mostly picks the
  ToF's.
- **The model picks a placement on the cell map:** wrong in the clear case (112: it chose
  a rectangle on free floor, "covers the black cells"). Asked to count black squares in
  a rectangle: 4 for ~9, 2 for ~0; distances read only to "about 100 cm".
- **Same object or not, from zoomed crops (9 cases):** 8 right, including the pouf under
  two labels and the chair labelled table. The miss: a box round only the chair's base,
  far away.
- **Fusing sightings:** the box's 7 sightings (direction tight, distance from the ToF or
  the camera) in one least-squares fit: every ray within 3-10 cm of the fused point; the
  single placements scatter 12 cm (rms).
- **`views_of_area` by code:** for the box's fused place, 10 snapshots; the box in every
  one, 2 never run through detect (13, 96); 5 views behind the table's legs left out.
- **The picture size:** llama.cpp fits a Gemma 4 picture to a token budget (16 px patches
  pooled 3 × 3) and enlarges a small one only to its minimum. Measured image tokens:
  160 × 120: 80; 640 × 480: 130; 768 × 576: 192; 960 × 720: 300. Detection on 20
  pictures, mean distance error against the ToF over 8 objects: raw 7.8 cm, 4.8× 4.8 cm,
  6× 5.0 cm; objects found 32, 38, 38 (the pouf in 115 and the plant pot in 146 found).
  Sources: [Gemma vision](https://gemma.ai/get-started/capabilities/vision/),
  [HF Gemma 4 processor](https://github.com/huggingface/transformers/blob/main/src/transformers/models/gemma4/image_processing_gemma4.py),
  [llama.cpp image tokens issue](https://github.com/ggml-org/llama.cpp/issues/21461),
  [ViCrop](https://arxiv.org/abs/2502.17422) (crops help small subjects in big pictures).
- **The review's points tested:** odometry poses made the box's rays meet a little
  tighter than corrected ones (2-9 cm against 3-10). The office chair (7 sightings, camera
  distances only): rays within 0-15 cm of one point, single placements scatter 53 cm;
  with the ToF in its boxes (the wall behind) the point moved 31 cm.

## 13 Dec 2026: the 6° bend's cause found; the score checks the heading by the camera (no fix yet)

- **How:** boot `5f73eb67` replayed from `recordings/score/5f73eb67.json` with the
  checks logged (scripts not kept). The step is two still frames, 4672 and 4673.
- **What was going on:** after snapshot 38 the robot turned right to 246°. Frames
  4597-4671 are missing (the kitchen's WiFi gap). 4672 was the first still check after it.
  The pose was then unsure by 20.7 cm and 3.6°.
- **The WiFi gap didn't cause that doubt:** it was 20.7 cm already at frame 4522, before
  the gap. It came from the drive across the room (snapshots 32-34, about 1 m) with a 4°
  heading doubt and no wall to check against. The robot counts odometry itself, so lost
  frames lose no position.
- **What the check matched:** the ToF saw an inside corner about 80 cm away: the 45°
  galley wall (wall 4, 1 m long, made 100 frames before) meeting the long wall (wall 2).
  Its hits were split between the two walls, and each set lay 19-28° slanted to its wall.
  The check moved the pose 28 cm and 3.8°, then 12 cm and 1.7° (turn scale +1.13 % to
  −1.23 %).
- **Why the hits got through:**
  - The corner rule drops a hit that fits two walls. These two walls didn't meet:
    wall 4's end was 33 cm from where their lines cross (30 cm makes a corner). So each
    hit fit only one wall.
  - The slant passed the gate. Wall 2's slant came mostly from one far reading (1.16 m,
    past the corner) among hits about 12 cm off the wall. The hits spanned only 25-40 cm,
    so their own slope spread was wide (4-10°). With the big pose doubt the gate's score
    was 11.7 and 15.3 (limit 18).
  - The walls disagreed because of an older offset: the first look round learnt +3.3° of
    heading, the drives after it carried that into 15 cm of position, and later checks
    took the heading back but not the position.
- **The score checks the heading by the camera** (`npm run score real`). Two snapshots at
  the same place and odometry heading (1 cm, 3°) whose pictures match: the pictures'
  shift (`sim/picture_turn.ts`, the upright edges lined up, f 188) is the true turn
  between them. A pair off says the corrected heading was wrong at one of the two.
  25 pairs in the three drives. The pairs off by more than 2°:

  | Pair (boot `5f73eb67`) | Camera | Odometry | Corrected |
  |---|---|---|---|
  | 28-29 | 0.0° | 0.0° | −2.7° |
  | 36-40 | −0.7° | 0.0° | −6.5° |
  | 37-39 | −1.2° | −0.4° | −6.5° |
  | 80-82 | −0.1° | −0.2° | −2.6° |
  | all 25 pairs, summed | — | 3.3° | 22.1° |

  - `readGrayPng` (`snapshot.ts`) reads the pictures back. The score's cache keeps every
    snapshot's last frame and the camera's f; the old caches got them added, their
    frames kept (so the old scores stay the same). A snapshot points to its frames by
    message number, the mapper by frame number: they differ (snapshot 39: 4675, 4698).
- **Three fixes tried, none kept** (the end points summed: 27.2 as it is; the simulator
  35.8, 22.5, 21.9 at 3, 1, 0.3 %):

  | Change | Pairs summed | Real end points summed | Drive 3's end |
  |---|---|---|---|
  | none | 22.1° | 27.2 | 13.4 cm, 0.4° |
  | drop measurements slanted more than 15° | 10.1° | 54.0 | 32.4 cm, 8.3° |
  | skip the checks at 4672-4674 | 8.5° | 59.0 | 35.5 cm, 10.2° |
  | drop hits more than 5 cm off their own line | 11.1° | 31.3 | 9.3 cm, 2.6° |
  | the same, 3 cm | 10.7° | 30.0 | 8.7 cm, 2.0° |

  - The line rule makes drive 1's end worse (1.9° to 5-6°) and the simulator worse at
    every drift (3 cm: 51.3, 39.5, 23.5).
  - One end point swings by 20 cm when a few frames change: alone it is a poor judge.
- **Decided (Daniel):** the bend is left as it is for now, on doc/WATCH_LIST.md. Next in
  the plan: furniture as shapes.

## 12 Dec 2026: the false tilt stops fixed: tilt_tau_s 3 s (flashed)

- Boot `00eee1c8`, PicoB's tilt watch after each move (`robot picob report`):

  | Move | tilt_tau_s | Ended | Outside band | Length (g) | Max pitch, roll (deg) |
  |---|---|---|---|---|---|
  | r180 | 0.5 | tilt stop at 83° | 430 of 1446 | 0.62-2.48 | 8.3, 18.6 |
  | r-180 | 0.5 | ok | 947 of 10291 | 0.84-1.83 | 1.9, 5.3 |
  | r180 | 0.5 | tilt stop at 50° | 415 of 1161 | 0.54-2.44 | 9.8, 19.9 |
  | r180 | 2 | ok | 1093 of 3802 | 0.40-2.69 | 5.6, 13.6 |
  | r180 | 2 | ok | 950 of 3792 | 0.56-2.54 | 4.4, 11.5 |
  | r-180 | 2 | ok | 862 of 3721 | 0.77-2.03 | 1.1, 3.4 |
  | d40, d-40 | 2 | ok | 0 | 0.94-1.13 | 1.0, 1.2 |

- Then `tilt_tau_s` 3 s: 31 moves, all ok, no tilt stop. Largest roll per kind:

  | Moves | How many | Largest roll (deg) |
  |---|---|---|
  | left 180-360° | 12 | 12.3 |
  | left 30-120° | 7 | 3.2 |
  | right 30-360° | 8 | 4.6 |
  | drives 30-50 cm | 4 | 3.4 |

- The lift test at 3 s (set at run time): Daniel lifted the robot during `r-720`, front
  up, then side up. Both stopped with "tilted too far" within 1 s (pitch 21.9°, roll
  21.3° at the stop; the other angle under 2.5°).
- PicoB's power-up `tilt_tau_s` is now 3 s; flashed (boot `033b2039`): `robot picob
  get` shows 3 without a set; an `r180` ended ok (roll 8.9°). The odometry test that
  leans the robot with gravity alone waits six tilt_tau_s (before: 3 s, enough for 0.5).
- Nothing clipped. Left turns shake much more than right ones. The samples inside the
  gravity band still pull the tilt sideways while shaking; with tau 0.5 s the tilt
  follows them past 15°. With 2 s it stays under 14° (set at run time, not flashed).
- The WiFi went quiet three times after the first stop (10 s, then 32 s: the server
  closed the link; it came back by itself). PicoA didn't restart (same boot); its TCP
  refused 9 writes. An `r-180` ran fully meanwhile, its answer lost.
- The CLI takes a command as one quoted argument too (`robot "picob report"`); the help
  says where `./robot` is, a tilt stop's watch is in `robot log`, and wraps its lines.

## 12 Dec 2026: link version 8 flashed and checked on the robot

- Both Picos flashed (boot `00eee1c8`). `robot status`, `robot get` (pre_ms 200,
  post_ms 200), `robot report`, `robot picob report`, `robot picob get`,
  `robot picob set tilt_time_s 0.5` and back to 0.3: each answered ok with its lines.
  `steer r30` ended ok.
- After that `r30`, PicoB's tilt watch: 4819 samples, 220 outside the gravity band,
  none clipped, length 0.54-2.72 g, largest pitch 5.5°, roll 12.4°. So even a small
  turn shakes well past 1 g; the 0.3 s rule kept it from stopping.

## 12 Dec 2026: the tilt fix on the robot; the communication redesigned (not flashed)

- **The tilt fix tested** (boot `db0fb7f6`, PicoB flashed): `r180`, `r-180` twice each.
  Both `r180` stopped with "tilted too far" (at 62° and 54°); both `r-180` ended ok. The
  shaking was mild (acceleration length 0.91-1.31 g, roll rate under 16 °/s), and the
  tilt rebuilt from the stored records stays under 2° (both filters). So what trips it
  is only in the raw samples, which the records average.
- **Asked (Daniel):** no debug streams on either Pico; no reflash to try something;
  the protocols designed as if this were the need from day one.
  [COMMUNICATION_PLAN.md](COMMUNICATION_PLAN.md), reviewed by a fresh agent. Its
  changes taken: CONTROL says motors off once PicoA has seen a safety stop (else a
  PicoB restarting after a stop switched them on again); sent at once when the motors
  switch; DONE counts the answer's lines; the send buffer 512 B → 2 KB; the printout
  collected only while its command runs (before: from when it was queued, so a
  `report` behind a move took in the move's lines); raw IMU left out until needed.
  Not taken: settings on PicoB only (Daniel: `robot set pre_ms 300`, the same way on
  both Picos).
- **Built:**
  - Link version 8: CONTROL (MOTORS and DRIVE in one, repeated), COMMAND, DONE; STATUS
    gone (its numbers in `robot picob report`).
  - PicoB: `console` (`report`, `get`, `set`); settings in odometry and drive; the
    tilt watch, sent with every tilt stop.
  - PicoA: `picob <text>` passed on (one at a time, 1 s for DONE); `get`, `set`
    (`pre_ms`, `post_ms`); `config` gone.
  - `common/setting.c`: the settings' get and set for both Picos.
  - PC: `robot picob`, `robot get`, `robot set`; `robot config` only the server's
    (auto_snap, correct); the still times no longer kept by the server.
- A code review (fresh agent): `tilt_time_s 0` stopped the motors at once, level or not
  (the time alone was checked); fixed, with a test. The rest small: stale comments, the
  plan's leftover history, a test for a refused `set`'s printout.
- Host tests, `npm test` (154), lint and both builds clean.

## 12 Dec 2026: the false "tilted too far" stops fixed in code (PicoB)

- **Why they happened:** the tilt filter pulled toward the accelerometer's direction on
  every sample. A hard shake clips the reading at ±2 g; when the up-down part nears or
  crosses zero, a small sideways offset becomes an angle near 90-180°, always the same
  way. In a host test (1 ± 1.5 g at 25 Hz, 0.05 g sideways) the tilt reached 50°.
- **Fix 1** (`odometry.c`): gravity only from samples whose length is 0.85-1.15 g;
  otherwise the gyro alone. The same shake: at most 1.7°.
- **Fix 2** (`drive.c`): the tilt fault only after 15° for 0.3 s (`DRIVE_TILT_TIME_S`),
  also while standing still between moves. 20° for 0.2 s, twice: no stop; held: off
  after 0.31 s. A fresh review found nothing important; its four small points fixed.
- Host tests, lint and the build clean. Not flashed yet.

## 12 Dec 2026: a drive round the room (boot f735872a): the tilt stops explained

- **Driven** by Claude after a server and robot restart (the new log check on): a turn
  round in 30° steps, a loop of gotos, small and large turns, five 8 cm drives; 33
  snapshots.
- **Camera:** didn't stop; the frame rose at every snapshot. The stale-picture note
  checked end to end: boot `b22612ff` replayed to a test server, noted for snapshots
  57-59 and no other.
- **"Tilted too far" again:** `steer r180` stopped at 135° (move 19). The IMU records of
  both stops: no lean (under 2°), but the strongest shaking of all moves (table in
  doc/WATCH_LIST.md); every turn in place shakes, straight drives don't. The code shows
  why shaking reads as tilt (the plan, Left, 1): the fix agreed (Daniel), for a fresh
  session.
- 12 turns of 30° came out 31° each by odometry.

## 12 Dec 2026: the checkerboard (f stays 188, no lens bend), wire 8's checks, the camera stopped

Boots `b22612ff` and, after a power-up, `196ead87`.

- **Checkerboard:** 5 × 7 squares of 35 mm (4 × 6 inner corners) on a box, its lowest
  row 6.8 cm up, 53 cm in front of the camera (the ToF: 54-55 cm). Claude drove the
  robot round it: centre and both edges at 53 and 41 cm, 30° and 45° from each side.
  16 pictures with all corners found (snapshots 1, 3-7, 9, 11, 16-17, 21-22, 25-26,
  29-30); the bottom half of the picture not covered (the board sits above the camera).
  OpenCV fit, 0.28 px rms; spread over 200 resamples of the pictures:

  | | Fit | 90 % |
  |---|---|---|
  | f | 174 px | 164-181 |
  | k₁ | +0.025 | 0.00 to +0.07 |
  | centre | 79.4, 57.2 | ±4, ±3 |

  - **No lens bend worth having**: k₁ ≈ −0.18 from the turns is ruled out (it would
    move the corners ~4 px at the edges; the fit leaves 0.3 px).
  - **f is weakly pinned by it:** held at 188, the fit is almost as good (0.290 px) and
    k₁ the same (+0.027).
- **f by distance steps** (snapshots 50-54, 8 cm steps toward the board): f 172 with
  odometry's distance (32 cm), 176 with the ToF's (33 cm). Wrong, as the tape showed: the
  robot moved about 35 cm (see below).
- **f by tape (decides):** the robot set square to the board by Daniel, the tape from the
  lens: 40 cm (snapshot 2 of `196ead87`, up-down spacing 15.96 px) and 80 cm (snapshot 3,
  8.10 px): **f 188 ± 4**, the value in `mounting.json`, which stays. Two tapes don't
  depend on where the lens's centre sits. A third tape, 51.5 cm (snapshot 56 of
  `b22612ff`): 184 from the lens's front, so the lens's centre about 1 cm behind it.
  Claude first wrote "f ≈ 174" from the perspective fit and the steps; the tape showed
  it wrong.
- **What the tape showed besides:** the ToF reads long, more so close up (+2 cm at 40 cm,
  +1 at 80, +3 at 51.5 by the earlier tape), so its steps come out short; odometry said
  32 cm for four 8 cm moves that were about 35 cm. Small turns too moved the picture
  ~25 % more than odometry's angle. In doc/WATCH_LIST.md.
- **Wire 8's checks** (README "The outline map and the correction", step 1; along yaw
  +58°, the board in the way of g400,0): from (15, 38), `steer g185,309` refused by the
  robot: "the point is 320.5 cm from the robot ...; a goto reaches at most 300 cm".
  After `r82 d150`, the same goto accepted and driven 88 cm, stopped 15 cm before the
  sofa (obstacle on the map). Both as expected.
- **A safety stop:** a 97° rotate in place stopped at 37° with "tilted too far" (PicoB);
  the floor was clear in the pictures, the cause not found. The next rotates were fine.
- **The camera stopped** at about 19:20 (frame 31132, Daniel's hand at the robot): every
  snap after it sent that picture again and said ok, until a power-up. The firmware
  waits for pixels forever and never notes that none come. Now the PC notes a picture
  more than 1 s old (`snapshot.ts` `stalePictureAgeS`, `ingest.ts`): checked on the stored
  snapshots, 0.07 s before, 174-253 s after. No restart by itself (Daniel). Both in
  doc/WATCH_LIST.md, a new list of problems to note when they happen again.
- **The page grew wider than the window:** the log keeps lines unwrapped, and the goto
  refusal (319 characters) widened the whole layout. Now the page's columns may be
  narrower than their content, and long log lines wrap (`app.html`). Checked by Daniel.
- **Review** (a fresh agent, Daniel's guide): the firmware side checked (a normal picture
  is at most a frame or two old; nothing legitimately over 1 s). Fixed: other docs still
  said the lens bend was measured or open (CAMERA_PARAMS, DATA_FLOW_PLAN, TODO); the rule
  in one function (`stalePictureAgeS`); the note before the store, so a failed store
  doesn't hide it; a comment in `snapshot.c` that the PC relies on the newest frame; the
  narrow-screen layout's column the same as the wide one's. Left: the note isn't tested
  end to end (sending a whole snapshot in `ingest.test.ts` is much test for one line).

## 12 Dec 2026: the page's start

- **The problem:** after a server start the page showed nothing for ~35 s: it waited
  for all four reads of a snapshot together, and the first outline map replays the
  whole boot (6 797 frames of boot `5f73eb67`, ~5 ms a frame in the mapper).
- **Built (agreed, Daniel):** the server builds the newest boot's outline map in the
  background when it starts (`main.ts`, a log line when done). The page draws the
  snapshot, picture, ToF grid and objects at once; the outline and cell map when they
  come, with "building the map…" in the map's corner; no goto by click meanwhile. The
  pill says "Robot not connected" instead of "Waiting for robot…".
- **Simplified in `app.js`:** the snapshot list parsed in one place (`readSnapshots`);
  `?snapshot=` read once at the start; the `loading` counter bumped only in `select`
  (an answer for another snapshot or boot is dropped there); a closed socket is a status
  `showStatus()` shows ("Server not reachable").
- **Checked on a test server** (a copy of the store, agent-browser): opened 2 s after
  start, snapshot #195's picture and ToF grid were up with "building the map…"; the
  map came at 36 s (log line). A reload then: everything at once. `?snapshot=39`,
  stepping back, and the server stopped (the pill, buttons off): as before.
- **Review** (a fresh agent, Daniel's guide): "building the map…" stuck if a
  snapshot's read failed; now cleared when the map read ends, whatever happened. After
  a boot change, an old boot's outline could land before the new boot's read started;
  now `select` drops answers for another boot too. The newest boot is now chosen by
  `listBoots` alone (the page's order), not a copy of its query in `main.ts`. Kept: the
  old map stays up under a new snapshot until its own comes (said in the comment).

## 12 Dec 2026: the page pans by keys; the run scored; the camera's tilt fitted

- **The page:** no mouse panning. No button starts a drag; the right button gives the
  browser's own context menu (Daniel); a left click only steers or picks a snapshot. The arrow keys pan one map cell
  (10 cm) per press (↑ more +x, → more −y), turn "follow" off, and are ignored while typing.
  The wheel still zooms. The bug it fixes: a right-button pan never ended, and the next
  left click sent a goto. Checked by hand by Daniel: good.
- **Review** (a fresh agent, Daniel's guide): a press-drag-release on the map counted as
  a click and would steer; now a click that moved more than 4 px is ignored.
  The arrow keys didn't pan while a checkbox had focus; now only text boxes, selects and
  the timeline keep them. Stale "tilt 0°" lines in DATA_FLOW_PLAN, TODO and OBJECTS_PLAN,
  and score.ts's TRUTH comment, fixed. Kept: a fixed 10 cm step per press (Daniel).
- **Scored:** the run's end (snapshot 195: x −7, y −16 by Daniel's tape, +5° by the
  camera) is in `TRUTH` (`score.ts`). `npm run score real`:

  | Drive | Odometry | Corrected |
  |---|---|---|
  | 1, after the look round | 0.0 cm, 4.9° | 0.1 cm, 2.3° |
  | 1, end | 2.1 cm, 3.2° | 0.5 cm, 1.9° |
  | 2, end of the square | 2.6 cm, 4.8° | 2.8 cm, 5.7° |
  | 3, the drift run's end | 17.3 cm, 5.6° | 13.4 cm, 0.4° |
  | summed (cm + °) | 40.4 | 27.2 |

- **The bump (Daniel):** the robot touched the white cabinet about 7-8 drives before the
  end. The ToF agrees with the wheels on the drives near it (163: 20.2 cm by the wheels,
  19 cm by the ToF; 171: 50.6 and 50 cm), so no forward slip shows. Drive 163 turned
  0.6° while driving straight (the most of the late drives); snapshot 170 sees the
  cabinet 21-27 cm away just before the half turn away from it. A sideways shove can't
  be seen; the end error is mostly sideways, so it may be part of it.
- **The camera** (scripts on a copy of the store, not kept; f in picture pixels):

  | Source | f | Tilt |
  |---|---|---|
  | Daniel's box (2, 105, 132, 172), picture only | 183 ± 5 | −2.2° |
  | the box with the ToF distance | 191-199 (rests on how the ToF reads) | −2.0° to −2.1° |
  | 25 turns (2-13, 44-55, 187-188, 193-194), no lens bend | 189-190 | — |
  | the turns with a lens bend | 194 at the centre, k₁ −0.18 ± 0.04 | — |
  | the wall's foot (25, 27, 29) | — | about −1.7° |
  | the kitchen's foot (43) | — | about −1.6° (dark, rough) |

  - The box's top (14 cm) sits just above the camera (10.8 cm) and its foot below, so its
    nearest corner gives the horizon with no distance: row 50.8 on average (±1 px over
    the 4 pictures), 9 px above the centre. Each snapshot's IMU pitch (about −0.65°) is
    taken out first.
  - **Kept:** tilt −2.0° in `common/mounting.json` (it was 0°, assumed). f stays 188
    (within 2 px). Boot 5f73eb67 got the new mounting (`npm run place-objects --
    --from-file 5f73eb67`; no detections to place again). Edge checks (18, 60, 66) not
    done: the turns were enough.
  - **Found, not used:** a barrel bend, k₁ ≈ −0.18: the placement code has none.
- **The 6° bend:** the corrected heading leaves odometry in one correction step, frames
  4672-4673 (the rotate after snapshot 38): −0.4° to −6.3°. It is walked back to about
  0° by snapshots 61-75. Odometry can't jump and come back, so the step is likely the
  correction's error; the kitchen walls mapped meanwhile carry it. The cause is not found
  yet: no fix.
- No flash needed: the firmware builds the tilt into `robot_mounting.h` but doesn't use it.

## 12 Dec 2026: the drift and camera run (boot 5f73eb67)

- **Done:** PicoA flashed with `main` of 12 Dec. One run through the living room and the
  kitchen, the agent at the CLI and Daniel out of the room. 195 snapshots, all moves at
  most 30° or 50 cm (Daniel's rule for this run), correction off on the robot.
  - It started with a look round (12 × r30). Then camera stands facing a bookshelf wall
    at about 120, 90, 60 cm, the kitchen with a look round, the dining table from both
    sides, the sofa side, the balcony bay, the back wall and the office corner. Then back
    to the start.
  - Not done from the old plan: the wire 8 checks, the 1 m square and the box stands.
    Daniel asked for the whole room instead.
- **Happened:** one 10 s WiFi gap in the kitchen (a rotate answered "no answer" but
  ran). The robot stopped before obstacles six times, mostly at dining chair legs, and
  was driven round each. One wrong-way turn by the agent put it near the window wall;
  it backed out.
- **Result, drift:** truth at the end x −7, y −16 (Daniel's tape), heading +5° (Daniel;
  the camera says 4.6°). Odometry was off by 17.3 cm and 5.6°, the PC's corrected pose
  by 13.5 cm and 0.4° (13 cm too far right). Not big and sure: no fix.
- **Result, maps:** the room has 45° walls (a balcony bay, a kitchen galley). The PC's
  walls find them. In its corrected frame the right and back walls meet at about 83°,
  against 89° by odometry: a lead (the plan). Furniture with legs gives no shapes.
- **Drawn:** `doc/room_outline_12dec.svg`, walls and 13 objects by hand from the ToF
  points (odometry poses) and the pictures, with a 1 m scale.
- What is left: [DRIFT_FIX_AND_CAMERA_CALIBRATION_PLAN.md](DRIFT_FIX_AND_CAMERA_CALIBRATION_PLAN.md).

## 12 Dec 2026: the outline map's open review points cleared; the next run planned

- **Decided (Daniel):** truth comes from the sensors; a hand measurement is a rough
  check only. Errors of 1-2 % are within what changes from run to run (battery, dust,
  worn wheels): only big, sure drift errors get fixed. So the lead "drive 2 learns its
  turn scale wrong" (−0.24 % against a hand-measured +1.3 %) is dropped. All the
  refactors done now, no side quests left.
- **Fixed:** the page draws each object by its own snapshot's correction (the outline
  view's snapshots carry it); `/map`'s path is the frames' corrected poses (the
  placement gives it), so `robot map --png` no longer needs the outline view for the
  robot and path.
- **Behaviour (PC only; `npm run score` the same on the real drives, the simulator
  0.1-0.3 off in total, no wall removed that still stands):**
  - a frame with even one hit on a wall (by `measure()`'s rule) doesn't count as seeing
    through it;
  - frames taken moving pass the measurement gate (`PoseCheck.near`) before they
    lengthen walls;
  - an end pushed out by hits beyond it is at least that unsure again; `corners()` moves
    an end only if the other line places it surer.
- **Refactors:** one drift model (the pose check's; `pose.ts`'s adding-up 3.5 % model
  gone). The mapper always keeps a `PoseCheck`: `correct: false` only skips the wall
  checks, so its walls now take the learnt model's smaller doubt. How long the pose stays
  well fixed is `PoseCheck.sinceMark()`, the doubt odometry's moves added since the
  two-wall check, signed so a turn back takes off what the turn added. Checking the pose
  has one owner (`Walls.checkPose`: measure, gate, Kalman step, apply). How sure the
  walls are is one object of two kinds (alone, joint). `OutlineMaps` needs only `Rays`
  of `CellMaps`, and `CellMaps` needs only a `Placement`; a failing outline map says so
  in the cell map's error.
- **Closed without code:** the robot's correction held in the store and in
  `Corrections` (a cache each live status needs at once); the C and TS twins; the
  rare step F timing cases (the correction is off). Listed as known limits.
- **Review** (a fresh reviewer): two findings fixed before the commit (the first "hit on
  the wall" rule was looser than `measure()`'s; `sinceMark` only added rises, so a turn
  back didn't take off what the turn there added); one left open (an end put on a corner can't grow past
  it); tests added for the moving frames' gate and for `recentred()`.
- PicoA rebuilt (`build/picoA/picoA_app.uf2`): the old file was older than the last
  firmware commit. All host tests pass.
- New plan: [DRIFT_FIX_AND_CAMERA_CALIBRATION_PLAN.md](DRIFT_FIX_AND_CAMERA_CALIBRATION_PLAN.md),
  one flash and one run for the drift test (truth from the ToF) and the camera data (every
  snapshot already has its picture, so no firmware change is needed).

## 16 Nov 2026: step 9's doc part (DATA_FLOW_PLAN.md): the docs and the diagram brought up to date

- ARCHITECTURE: the robot's window-only map and floor first, `room`, the map
  command, snapshots version 3 without a map, wire 8 (corrected, map part, the
  refusal ends), `correct`, the 3 m goto, RAM ~87 KB; the PC's maps (the cell map's
  helper, the outline maps and the pose correction), `api/corrections.ts`, the store's
  raw-odometry readers, `sim/` and `npm run score`; tests; Daniel's decisions of 15
  and 16 Nov.
- README: the robot tests for steps 5-6 and for the outline map and wire 8; stale
  tests fixed or dropped ("Recording", the map's tiles on the robot, a snapshot sent
  again whole); the memory table; the docs list.
- TODO: a new "Next" (flash, the robot tests, measured drives); drift correction and
  the full-turn check as they now are; what the imu training data lacks.
- DATA_FLOW_PLAN: where we are, the maps, names and modules (outline maps, not line
  maps).
- The diagram: boxes `pc.correction`, `api.corrections`, members for the correction
  on both sides and the outline maps; flows `outline-map`, `correction`, `corrected`
  (39 modules, 16 flows, 474 references, clean). A fresh review's findings fixed (stale
  `robot map` texts, PicoA alone to flash, byte counts, history out of the plan).
- Left of step 9: the flash and the robot tests.
- Daniel confirmed: the imu model needs only the IMU records and the 10 Hz poses; no
  wheel counts, no faster odometry.

## 16 Nov 2026: the PC's correction beats odometry on the two measured drives (replayed)

- Scored by a replay script (outside the repo): the two drives of 15 Nov against
  Daniel's truth (three points), and the simulator's scenarios at turn drifts of 3, 1
  and 0.3 %, 3 seeds. Sum of cm and degrees off, real drives: odometry 17.5, as built
  38.6, now 13.3. Simulator: as built 60 / 49 / 45, now 36 / 21 / 22 (odometry 185 /
  66 / 26).
- Kept: (1) the turn scale learnt in the filter's state (2 % unsure at the start), the
  rest of odometry's error random; (2) only still frames check the pose, the still
  frames of one stand counted as one. Each alone: (2) without (1) 24.7 on the real
  drives; (1) without (2) 75.8 (drive 1's one wall, from far hits on two surfaces,
  taught a 5.6 % scale while turning; drive 1 ended 35° off).
- Tried, dropped: a new wall's direction doubt from its hits, and a frame's hits
  counting less when they fit their line badly (no change on the real drives, mixed
  in the simulator); checking also on frames driving straight (real drives 28.5); a
  turn scale 3 % unsure at the start (a first look round with noise and no drift
  slid 8.7°; with 2 %, 4°).
- Daniel decided: the correction stays off (the robot's own recent map is enough
  against obstacles); a wall corrects what it can, no waiting for two walls.
- Tried on 15 Nov on the first drive's replay, none kept (moved here from the plan; end
  against the truth, odometry 2 cm, 3°):

  | Change | Heading after the look round (truth 18°) | End |
  |---|---|---|
  | none (as built then) | 23.4° | 15 cm, 3.8° off |
  | a new wall's doubt from its hits, and one measurement a stand | 22.3° | 16 cm, 25° off |
  | the same, and the pose's turn doubt 1 % (not 3.5 %) | 15.6° | 10 cm, 1.7° off |
  | only the turn doubt 1 % | 15.8° | 9 cm, 2.9° off |
- Review fixes: a stand's frames weighted after the gate (it asks each frame alone);
  the learnt scale forgotten a little with each turn; the lengthen-only rule moved into
  `Walls.measure`; a test that the scale is learnt either way (turns 3 % larger, 2 %
  smaller); `mapper.turnScale()`. The scoring script went into the repo
  (`npm run score`). Learnt on the real drives: 0.78 % (drive 1), −0.24 % (drive 2,
  where the truth says about +1.3 %).

## 16 Nov 2026: a goto's point at most 3 m from the robot (Daniel)

- A goto farther than 3 m from the robot is refused (it used to drive 3 m towards it,
  `limited`): the robot checks the distance, the clip and the result `limited` are gone,
  `robot check` fails it the same way. Daniel also decided the page keeps drawing and
  taking clicks by the PC's correction.

## 16 Nov 2026: refusals say why; a goto's range from the robot (wire 8, not flashed)

- The two to-dos from the gotos refused after the second drive. The robot's refusals
  each have their own end (`out_of_range`, `busy_move`, `busy_snapshot`, `busy_bulk`;
  `refused` is now only "not a command"), and its line names the value and the limit.
  The PC's answer says it in words, no longer "robot log says why".
- A goto's x and y are checked against where the robot is (±300 cm each), not where it
  was switched on; the PC's answer for a goto too far names the map's point, the point the robot would get and the corrections that
  turned it. The page's own check against the start is gone. Tests on both sides; the
  golden wire bytes written again.
- Review: the PC's own check before sending used the last status pose, still in the old
  correction's frame right after a correct, and rounded unlike the robot. Dropped: the
  range is checked on the robot only; the PC explains the robot's refusal.

## 15 Nov 2026: the second drive (boot `da005bff`), correction off

- PicoA flashed with the floor fix and message (wire 7). `rotate 0`, then a 1 m square
  turning left with corners of 4 × 30° and 30° back (Daniel's rule): all moves ok, no
  floor stop. No look round and no goto home (not the first drive's pattern; the
  agent's choice).
- Truth (Daniel): 11 cm forward, 14 cm right, about 20° left. Odometry 2.6 cm and 5°
  off; the PC's corrected pose 10 cm and 1° off.
- Then Daniel drove it by page clicks; four clicks were refused by the robot (goto past
  its ±300 cm range: the PC turned each click by a correction that had run away to
  164 cm and -27°, though the correction was off). The refusal named no reason. Replay:
  the PC's heading doubt had grown to 35° (3.5 % of every turn), so unsure walls could
  turn the pose. The agent drove the robot back by odometry; Daniel switched it off.
  Plan: "Driving by hand after the second drive".
- Daniel: two drives in one room are too few to change the algorithm; proposed instead
  a dozen data drives in several rooms with measured truth, and a scoring replay (plan,
  "Next: data drives, then the algorithm"). Also: during physical tests Daniel runs
  the server (AGENTS.md), after the agent restarted it unasked.

## 15 Nov 2026: the first drive with step F (boot `0a203718`)

PicoA flashed with step F (wire 6); PicoB unchanged.

- **Drive:** `rotate 0`, a look round (12 × 30°), then a 1 m square turning left in 30°
  steps, the last side a goto to (0, 0). Every move ended ok; every correction was
  taken; the robot's correction always equalled the PC's. Side 3 was refused at first
  ("obstacle 15 cm ahead (map)"): the floor-first rule (`cell_map.c`, 25 cm) counts
  floor not yet seen with the 15 cm stop margin, so one such cell beside the path
  blocks the start; a 30° turn left and back let it see the cell.
- **Measured by Daniel:** after the look round the robot faced 18° (odometry 13°, PC
  23°). At the end: 15.5 cm forward, 0.5 cm right, 0° (odometry 13 cm, -3°; PC 0 cm,
  +4°). The ToF agrees: the wall ahead reads 12-16 cm closer than at the start.
- **So the correction made the pose worse.** Odometry is far better than the simulator
  assumed (2.5 cm and 3° after about 4 m and two full turns; "30° comes out as 31°" is
  the turn, not odometry's error).
- **Why (offline replay):** the only wall of band "above" was made at the robot's first
  frames from 5 far hits (184-201 cm, 38 cm span) of two surfaces at different depths:
  a line at -65°, where the wall is square to the robot. Its doubt was set from fixed
  numbers (5 cm, and its edge's length), not from those hits, and the filter then
  trusted it (0.8 cm, 2.2°). Without the pose check (walls looked for every 10 frames
  only) the band's walls come out at -85° and -95°. Two quick tries (each half of the
  hits must run the line's way; the outline's edge as the new wall) did not help;
  reverted.
- `robot config correct on|off`, off by default, until the correction is better than
  odometry on this drive's replay.

## 15 Nov 2026: the outline map, step F (the correction sent to the robot)

The plan is [OUTLINE_MAP_PLAN.md](OUTLINE_MAP_PLAN.md). Changes PicoA (not flashed)
and the PC; wire 5 → 6.

- **Built:** PicoA's `correct` command; the correction applied in `body.c` to each
  odometry report and moved for the kept ones and `pose.c`'s history; the "corrected"
  message before the answer. On the PC: `robot_corrections`, the store's readers giving
  raw odometry back (`correction.ts` `rawOf`), `api/corrections.ts` sending the
  correction after each snap and before each move and turning goto places into the
  robot's frame. The page sends goto in the map's frame; `robot check` asks in it too
  (step E's "robot's own frame" is gone). `inRobotFrame` removed. The fake robot takes
  `correct` and replays corrections.
- **Chosen while building:** the robot says which correction it applies by its own
  message ("corrected"), not the PC by the answer: answers aren't stored, and the
  message puts it in order with the frames, also in a replay.
- **Review (fresh subagent), fixed:** the page drew the snapshot's robot and camera
  corrected twice (its pose came as sent): now raw too. "corrected" could overtake
  frames or a snapshot still in the bulk lane (a resend after WiFi dropped, or with
  auto snap off): the robot refuses `correct` then. The drift test stored snapshot 3
  uncorrected, so it proved little: now the drive runs twice, with and without the
  robot taking the correction, and outline, path and cells must agree. The CLI help
  still said goto takes odometry. The logged turn wasn't wrapped; the PC's copy of the
  robot's range limit dropped (the robot refuses). Left open: see the plan, "Left open".
- Also: four stale references in the architecture diagram fixed (three from step E).
- **Full review before the robot test (fresh subagent):** no bug in the design. It
  proposed a limit of 5 cm and 3° on one correction (the robot's newest cells are off
  by a jump until new frames redraw them); Daniel declined it: no magic numbers, the
  correction is what the walls say. Fixed: "corrected" is sent again on every new
  connection (one lost with a WiFi drop left the PC filing by the old correction); the
  fake robot numbers its snapshots on from the last one and corrects their poses
  (re-sent old numbers made the PC rebuild its map and send corrections back and
  forth in a dry run); a goal click before the outline map has loaded is refused;
  tests for body and pose together and for a refused correct; the plan's "maps agree"
  check made "agree to about the logged corrections".
- **Dry run** with the fake robot replaying `cc0e4e65` into a test server: the PC's
  correction (1.9 cm, -1.3°) sent once before the first move, not again for three more
  moves; the row stored (0, -5 mm, -1.32°).

## 12 Nov 2026: the outline map, step E (the page)

The plan is [OUTLINE_MAP_PLAN.md](OUTLINE_MAP_PLAN.md). PC only: nothing to flash.

- **Decided with Daniel first** (plan, "Decided (Daniel, 12 Nov)"): the map updated
  after each move; only the corrected pose shown; the corrections in the log, not on
  the map; removed walls not shown; cells and outline as two toggles that can both be
  on; `robot map --png --lines` draws what the page draws; a new step F sends the
  corrected pose to the robot. Then, asked mid-step: the PC's cell map placed by the
  corrected pose too.
- **Built:** `OutlineMaps` (`maps/outline/index.ts`) in place of `outlinesAt()` and
  `wallsAt()`, which built the map from the first frame on every read (2.8 s at 774
  frames, growing): one forward-only mapper per boot, fed snapshot by snapshot, the
  outlines and correction kept at each. A log line per stored snapshot. The page's
  `/outline` read and its toggles; everything drawn corrected. `CellMaps.placeBy()`.
  `robot check` asks in the robot's own frame.
- **Measured** on the stored drive (`cc0e4e65`): 3.5 s for the first read after a
  server start, 0.1-0.3 s a new snapshot, 11 ms a past one. A replay with the fake
  robot logged the corrections live (at most 1.9 cm and 1.6° there).
- **Tests:** the kept mapper is fed only new frames; a past snapshot as a fresh
  mapper draws it; the simulator's drifting `square` drive, stored, gives a
  correction over 3° that the robot, path, log and cell map all use (its blocked
  cells nearer the true walls than odometry's).
- **First review (fresh subagent):** `robot walls` wrote the tables from the kept
  mapper after letting go of it, so the next move's frames could slip in: it now
  builds its own. Objects drawn corrected; a boot switch could show the old boot's
  outline; no path or dots while the outline loaded; the goal kept in the robot's
  frame. Tests added for the restart and a non-zero correction.
- **Second review:** `robot check` mixed the corrected map with goto targets in the
  robot's frame: now it asks in the robot's frame. A feed failing part way left the
  kept mapper with frames given twice: it is built again. The page fetches map and
  outline together. Left open: the two maps' link both ways (plan, "Left open").
- On the way, a test server opened the real database once and `robot walls 28`
  rewrote its derived tables (`walls`, `wall_sightings`, `frame_poses`, same
  content); test servers now use their own `RECORDINGS`, as the README says.

## 12 Nov 2026: the outline map, step D (removal)

The plan is [OUTLINE_MAP_PLAN.md](OUTLINE_MAP_PLAN.md). PC only: nothing to flash.

- **First, the pose check's weak spot** (with noise but no drift the pose was pushed
  up to 30 cm off). The plan's guess, still frames counting as new each time, was
  tried: the n-th still frame in a row counted 1/n. Mixed (`door` better, `loop`
  worse, most runs a little worse with drift): dropped. Traced instead: it happens
  while driving through the door, moving frames shifting the pose 3-8 cm each; in
  `loop` the error stays within the pose's own doubt. Left open.
- **Built:** `walls.seenThrough()` and `fixedApart()` (`walls.ts`): a wall seen
  through while the pose is well fixed goes, from the pose check too; the mapper
  keeps the last check against two walls and lists the walls removed
  (`mapper.removed()`); scenarios `board-removed` and `board-stays`.
- **Found on the simulator:**
  - The box of `box-removed` never was a wall (its sides are 30 cm, a wall needs
    40): hence the board, 1.2 m long and in every band.
  - Both walls fixing the pose in the same frame almost never happens (the view is
    45°): now the last such check counts while odometry added at most 2 cm and 3°.
  - Seeing 30 cm past the line (as for wall ends) never happened behind the board: a
    sight ends 15 cm before what it hits. Now 10 cm. Without noise the board then
    goes at the first look with the pose fixed.
  - One wedge a frame removed real room walls (far readings smear past them); two
    are needed. A wedge crossing near a wall's end did too: the margin includes two
    of the end's spreads.
  - A removed L1 or L2 wall came back in the same frame, made from the outline's old
    hits of the board (short, with vague ends: then never seen through again).
    Fitting new L1 and L2 walls to the frame's hits, as "above" does, lost most of
    them (`square`: none): dropped. Instead the outline forgets the spots on a
    removed wall's line.
- **Review (fresh subagent):** nothing blocking. Fixed:
  - the "just checked" window compared the fix's pose with the pose now, so a full
    turn on the spot counted as no turn: now the doubt odometry adds is summed frame
    by frame;
  - the test of "a wall doesn't fix the pose for its own removal" passed without that
    rule (its other wall was parallel);
  - the rule was split between `mapper.ts` and `walls.ts`: now `fixedWithout()` in
    the mapper owns it (and is tested on its own), `seenThrough` gets a yes or no;
  - walls of the last fix that were merged away or removed since still counted;
  - `forget()` had no test and its own geometry (now `coords`); `crosses()` and
    `endsSeen()` repeated the seeing-past test (now one `seenPast()`); a merge kept
    one wall's count of frames seen through (now the smaller); a resync every frame;
  - the plan held history and gave the board's gap as both 30 and 40 cm.
- **Measured:** no standing wall removed (9 scenarios, 10 seeds); the board gone in
  7 of 10 seeds (else one L2 wall stays), without noise at steps 12-13; L1 and L2
  walls and the pose errors as before step D; the stored drive unchanged (nothing
  removed, 2.8 s).

## 12 Nov 2026: the outline map, step C (the pose check)

The plan is [OUTLINE_MAP_PLAN.md](OUTLINE_MAP_PLAN.md). PC only: nothing to flash.

- **Built:** `pose_check.ts` (the pose and the walls of band "above" in one Kalman
  filter), `kalman.ts` (the one Kalman step), `walls.ts` split into `measure()` and
  `apply()`, the mapper places each frame by the corrected pose; wall ends that move
  both ways, and corners; `npm run sim -- <name> --no-correction`.
- **Tried and changed on the simulator** (a 5-seed mean of the end error guided it):
  - As the plan said, no covariance between pose and walls: each check made both
    look sure, new walls took up the drift (`square` 9-17° off). Checking against
    each wall's whole doubt instead: no better. Then one covariance over pose and
    walls (EKF-SLAM): the turn-on-the-spot rooms to about 1-2°.
  - Wrong corrections came mostly from a corner's other wall, not known yet: its
    hits gave false slopes. Now hits whose wedge covers a wall's end don't measure
    it, a hit fitting two walls at an angle is not used, and hits past an end must
    lie on the line by their own spread. With these the exact rooms stay exact.
  - New walls were placed from the outline, which holds hits placed by older poses:
    in "above" a new wall is now fitted to the current frame's hits. A first version
    took hits round the edge's start, not its middle, and could flip the line after
    its ends were set (both fixed). Fitting the new wall's doubt from its hits, and
    making walls only while still, were tried and made things worse.
  - A new wall made while moving gets twice the doubt (one drive ended 28 cm off,
    now 10 or under); a frame's slope is never surer than 2° still, 6° moving.
  - Wall ends (Daniel asked mid-step: an end seen face-on is vague; from the side the
    corner should be placed better, and ends should move, not only grow): each end
    has a spread and is measured between the last hit and the first wedge seeing past
    the wall; corners where two walls meet. Found while doing it: a smeared hit just
    behind a wall counted as seeing past it and froze an end (now it must see 30 cm
    past); a merge could loop forever (the rename was recorded after the number changed).
- **Review (fresh subagent):** the joint filter's Jacobians and signs checked out.
  Fixed: the outlier test never reached the outlier rule (it does now, and fails
  without it); walls were lengthened by hits placed before the correction (they are
  moved by it first); a wall's covariance copy could go stale (one `sync()` now);
  `things` finding 3 of 4 walls without correction is now stated and held by a
  test; a test caps the noise-without-drift weak spot. Written into the plan for
  step D: two owners of the walls' doubt, still frames counted as new each time,
  the doubt growth reading its own state, corners overriding the end filter, the
  first-guess limits.
- **Numbers** (5 seeds, end error): `square` 10.7° → 1.4°, `things` 10.7° → 0.8°,
  `box-stays` 21.1° → 1.4°, `loop` 27 cm/12° → 9 cm/2°, `door` 55 cm/21° → 23 cm/4.4°.
  The stored drive builds in 2.9 s.

## 12 Nov 2026: the outline map, step B (the walls)

The plan is [OUTLINE_MAP_PLAN.md](OUTLINE_MAP_PLAN.md). PC only: nothing to flash.

- **Asked first:** is this SLAM? Answer given to Daniel: yes, a stripped-down
  EKF-SLAM with walls as landmarks, no particle filter, past poses not corrected.
  Daniel kept the plan and asked to mark graph SLAM and the particle filter as
  alternatives for later (the plan's last section).
- **Built:** `walls.ts` (each band's walls, moved by each frame's hits with a Kalman
  step, new ones from the outline's wall edges every 10 frames, merges), `pose.ts`
  (the pose's doubt), `mapper.ts` (the object on top; the simulator and the store
  reader use it), `colours.ts` (out of `index.ts`; walls brighter the surer). The
  tables `walls`, `wall_sightings`, `frame_poses`, written by the new `robot walls`.
- **Tried and changed on the simulator:**
  - With noise the planned rule found almost no walls (far hits smear, as step A
    found). Max-distance simplifying at 5 cm did not help either: the border points
    zig-zag about ±5 cm. Now a second rule: 1 m or more whose points fit a line to
    5 cm (root mean square). It first reached round corners: its ends are trimmed
    to points on the line.
  - Snapping border points to a known wall within 6 cm left spikes (points 6-13 cm
    off): 12 cm now.
  - With drift, walls placed from a drifted pose read as sure (the filter takes
    each frame's pose error as new). Raising the wall's doubt to the pose's inside
    the filter made walls swing, up to 26 cm off. Now the pose's part is added only
    when saying how sure a wall is (`doubtOf`).
- **Review (fresh subagent; a first one stopped at a usage limit):** one fix, taken:
  merging walls in a chain could bring back a wall already merged away (the tables
  then disagreed); the merge now starts again after each pair, with a test. Written
  into the plan for step C: split the wall update into measure and apply; "how
  sure" counts the pose twice; the 12 cm snap swallows a box near a wall; walls
  only grow. Checked and fine: the Kalman step, the re-centring, the signs, the
  gate, the fit rule, the tables in one transaction.
- **Numbers:** without noise each wall found once within 1 cm; with noise, band
  "above", within 5 cm and 2°; L1 and L2 rougher. With drift the walls are off by up
  to 23 cm. The stored drive builds in 2 s (1.1 s before) with 13 walls.

## 11 Nov 2026: the outline map, step by step

The plan is [OUTLINE_MAP_PLAN.md](OUTLINE_MAP_PLAN.md). PC only: nothing to flash.

- **Step S, the simulator** (`pc/robot/src/sim/`, `npm run sim -- <scenario>`): a
  made-up room, a robot with a true and an odometry pose, a ToF with the measured
  noise, a picture per step with a slider, seven scenarios, nine tests.
  - It gives posed frames and rays, not sights: the real `sightsOf()` turns them
    into sights, so only the helper and the store are replaced.
  - Changed while building: a zone reads what its middle ray meets, not "the
    nearest thing inside it". The nearest thing pulled a wall seen at an angle up
    to 5 cm closer, so the no-noise room was not exact.
  - Changed while building: a zone is hit only at the heights the helper gives it
    (its rays at 1/6 and 5/6). With the full zone a 10 cm box showed up in L2.
  - Review (fresh subagent): two things to fix first, both taken. The sim had its
    own floor/obstacle rule: floor readings smeared while moving became phantom
    things beside the robot (113 hits closer than 30 cm in the empty big room).
    Now the robot's rule and heights are copied from `tof_rays.c` and a test
    compares a frame's rays with the real helper's; floor readings don't smear.
    The `door` drive took the true robot through the door post: the door is 1.2 m
    wide now and a test keeps every scenario's robot 20 cm clear of everything.
  - Also taken: one place for the map under test (`play.ts`); the edge noise only
    at a jump between neighbouring rays (it also hit slanted walls); the drive and
    the noise draw from two random sources; `allFaces()`; the command's exit code.
  - Seen on the pictures: with all noise and drift the line map of today draws 14
    to 45 loose lines a band, fanned out by the drift. The simulator shows the
    problem the plan is about.

- **Step A, the outline** (`pc/robot/src/maps/outline/`; `line_map.ts`,
  `straight.ts` and `lineMapsAt` removed, `sights.ts` moved over). One closed
  outline per band and an island round each thing, as wall, rough and guess edges.
  `robot map --png --lines` and the simulator draw it.
  - How the gap before a wall is closed was thought through first (sights end a
    margin before what they hit). Considered: seeing free up to the hit (leaks
    behind walls seen at an angle), filling squares between floor and hits (thin
    fingers towards far hits). Built: border points are moved onto the nearest
    standing spot beyond them.
  - Tried and changed on the simulator: moved points ran back and forth along a
    wall (136 edges for a square room): a spot met again within 8 points drops the
    points between. Hits one zone apart at 1.5 m were not joined (gap limit 15 cm):
    30 cm now. The band "above" stayed a circle (no wedge covers it closer than
    40 cm): closer than 45 cm any wedge counts. Moved points made small knots at
    box corners and door posts (up to 47 crossings a scenario): a loop is cut at
    the crossing point, after simplifying.
  - Which wedges see a band's floor free: those covering the band's lower part.
    With "any overlap" a wedge grazing a box's top called the box's inside free.
    With a stricter rule a ring between two rows' reach stayed unseen.
  - Review (fresh subagent): fine to commit after one fix, taken: cutting a knot
    kept the side with more edges, so a jagged knot could win over a room of four
    long walls; now the longer side in metres stays (a test holds it). Also taken:
    a hit in the start square gave no outline at all (the start square never
    stands now); a comment that said the opposite of the code; tests for an island
    and for the start square. Dropped as overkill: the "same spot again" rule
    round a loop's end (the numbers stay the same without it). Written into the
    plan: loops crossing each other are not prevented; floor cut off from the
    start is not drawn; the reviewer's design notes for B and C.
  - On the stored drive (boot `cc0e4e65`): 17 to 23 loops a band, closed, built in
    1.1 s; 1.6 m of wall in all, the rest rough or guess.

## 11 Nov 2026: the line map (step 7), substep by substep

Step 7 of [DATA_FLOW_PLAN.md](DATA_FLOW_PLAN.md); the design is in
[LINE_MAP_PLAN.md](LINE_MAP_PLAN.md). PC only: nothing to flash.

- **The plan was redone before coding.** The 7 Nov draft
  ([LINE_MAP_PLAN_OLD.md](LINE_MAP_PLAN_OLD.md)) was measured on boot `cc0e4e65` (774
  frames) and simplified with Daniel: three independent maps, one per band; no
  quadtree; one merge rule instead of three joins; no real and open ends; scores per
  5 cm step instead of stretch lists; built from the store at a snapshot, no live
  path; "nothing" zones ignored (24 of 49,536).
- **Substep a, sights** (`maps/line_map/sights.ts`; the helper's `R` answer also gives
  the sensor's position, 21 → 33 B a zone). A zone is one flat wedge with its
  heights along the way. Changed while building: a sight is not cut per band; only
  its hit is (`inBand`), and see-through will test heights instead. Otherwise a wedge
  passing under a table top would remove the table's line.
  - Review (fresh subagent): fine to commit. Taken: `heightsAt()` as the one owner
    of the wedge's height formula; a test of the 5 cm margin. Left: the caller
    passes the zone angle; a "beyond" reading also loses the margin (simple first).

- **Substep b, pieces** (`maps/line_map/pieces.ts`): one row's hits broken at
  missing hits and distance jumps, split with Ramer-Douglas-Peucker, a lone hit as a
  stub. Changed while building: the break rule is a jump in distance (20 % plus
  3 cm), not a gap in zone widths, which broke up every wall seen at an angle.
  - Review (fresh subagent): fine to commit. Taken: an end made by a split stops at
    the shared hit (both pieces stuck out half a zone past a corner, behind the
    other wall, where see-through can't reach); `fitWeight` named apart from
    `weight`. Left: a shared split hit counts twice when both pieces join one line.

- **Substeps c + d, the map: the confirmed merge dropped, spots kept instead**
  (`maps/line_map/line_map.ts`, `straight.ts`; `pieces.ts` removed).
  - Built first as planned: each frame's pieces merged into lines (a fitted carrier,
    a score per 5 cm step). Its hand-made tests passed. On boot `cc0e4e65` it gave a
    tangle: 521 lines in "above" (210 m of line in a 5 × 5 m area), fans of lines
    at every direction around each surface. Tried and not enough: matching by hits
    instead of piece ends; a direction only for clearly long lines; hits only
    within 1.3 m (still 218 lines).
  - Why: 80 % of pieces have 1 or 2 points, so their direction is noise, and each
    piece that fitted no line started a new one. Also 87 % of the frames are taken
    while moving, and hits beyond about 1.2 m smear 20-30 cm along the ray.
  - Now: hits are kept in 5 cm spots (weighted middle, score, frames, heights);
    sights lower the spots they saw through; lines are made when read, through
    groups of nearby spots. Fitting tried in order: Ramer-Douglas-Peucker on the
    points ordered along their main direction (zigzags through thick groups); a
    looser thickness limit (still zigzags); the straight stretch through the most
    points, taken out again and again (kept: 58 straight lines in "above").
  - Review (fresh subagent): fine to commit. Taken: number keys for the squares
    (`add()` 5-7 times faster); `add(sights)` takes a flat list (rows were only for
    pieces); `Hit.sigmaM` dropped; the refit repeated while the stretch grows (a
    long noisy wall came out as two lines); tests for the score cap and for
    counting a frame once. Written down as known limits: a still robot forgets
    slowly (only a wedge's middle half sees through); heights are the wedge's.

- **Substep e, the reader and the picture** (`maps/line_map/index.ts`:
  `lineMapsAt()`, built from the store at a snapshot like the cell map, no cache;
  `api/map.ts`; `robot map [n] --png --lines [--no-cells]`, files `<n>-lines.png`
  and `<n>-lines-only.png`). On boot `cc0e4e65` at snapshot 28 the lines lie on
  the cell map's blocked columns: 23 / 29 / 58 lines in L1 / L2 / above. The
  architecture diagram's line map module is marked built.
  - Review (fresh subagent): fine to commit. Taken: one build time in the docs
    (measured 0.9 s, then 0.4 s; the docs said 2 s); `BandName` as a type, so a
    renamed band fails the typecheck instead of vanishing from the picture; the
    plans cut to state and what is left. Left: `lineMapsAt() ?? []` in `reads.ts`
    (null can't happen there).
  - No separate end-of-step review was run: substep e's reviewer also checked the
    whole step's docs and state.

## 10 Nov 2026: steps 4f, 4h, the measurement run (4i), the PC's cell map (step 5), the robot's window-only map and floor first (step 6)

Steps of [DATA_FLOW_PLAN.md](DATA_FLOW_PLAN.md). Both Picos flashed once (commit
`6583e88`) for the measurement run; steps 5 and 6's PicoA changes are not flashed yet.

- **Step 6, the robot's map: window only, floor first** (PicoA, helper, PC; wire 4 → 5,
  snapshot 2 → 3):
  - `house_map` left PicoA (`cell_map_keep_tiles` hook: NULL on the robot, `house_map`
    in the PC helper); dead dirty-tracking and clear-counter functions left
    `house_map`. Snapshots lost `SEC_WINDOW`, `SEC_TILES` and `map_clears`
    (`SNAPSHOT_MAX` 38912 → 22528), freeing ~36 KB of PicoA RAM. On the PC, the
    `map_*` columns and `snapshot_tiles` table are dropped on open, and `columnOf` /
    `windowColumns` left `snapshot.ts` (`cell_map_column_of()` in C is the one owner,
    returned by the helper's `V` and `K` commands).
  - **Floor first** (decided with Daniel):
    - `cell_map_clear(x_m, y_m)` centres the window on `(x_m, y_m)` and seeds 35 cm
      around it as `COLUMN_DRIVABLE` (both at start and on `clear_map`).
    - Rays passing through G beyond 50 cm (`NO_FLOOR_MAX_M = 0.5f`) are ignored:
      measured on boot `cc0e4e65` (4i), where all 60 false `COLUMN_NO_FLOOR` columns on
      the shiny parquet came from row 6 (~55-65 cm), 0 within 50 cm.
    - `cell_map_obstacle_along` and `room.c` stop 15 cm before `COLUMN_BLOCKED`,
      `COLUMN_OVERHANG` or `COLUMN_NO_FLOOR` at any distance in both directions, and on
      a forward drive before unidentified floor (`c != COLUMN_DRIVABLE`) within 25 cm of
      `(x_m, y_m)` along the path (`FLOOR_LOOK_M = 0.25f`). With 35 cm seeded, a 1 m
      drive starts (`room_drive` pre-check passes) and checks the floor every frame as
      it moves.
  - **`robot map --robot [--png]`:** sends `"map"` to the robot, which sends its
    10.8 KB window in 9 `WIRE_MAP_PART` bulk messages (1,205 B each, fitting inside
    `WIRE_PAYLOAD_MAX = 1400` without growing `link_pc`'s ring wrap buffer).
  - **Whole-building PNG:** `mapPng` in `pc/robot/src/api/map.ts` draws all tiles in
    `view.tiles` together with `view.window`, the path and the robot.
  - **Review fixes:** serialized `CommandRunner.askMap()` so concurrent `--robot` map
    requests cannot race on `"mapWindow"`; made `CellMaps.columnsOf(cells)` independent
    of DuckDB boot lookup; moved `send_map_window`'s 1.2 KB message buffer in
    `commands.c` from `static` to the stack; added `"map"` support to `FakeRobot` and
    `askMap()` tests to `queue.test.ts` and `fakerobot.test.ts`; made `MapView.window`
    and `mapPng` non-nullable, removed unused `MapView.tiles[].sequence`, and made
    `mapPng` paint the live window unconditionally over stale tile pixels; cleaned up
    comments in `cell_map.c`, `test_cell_map.c`, `queue.ts`, `store.ts` and `snapshot.ts`.

- **Architecture diagram checked against step 6:** clarified window and tile ownership,
  floor seeding and ray limits, map-free snapshots, and the map command's answer/pose
  join. A fresh review caught the PC map's missing tile bytes (maximum 38,410 B), a
  startup-only drive flow labelled as also covering running checks, and the missing
  answer input on the map graph; all three were fixed.

- **Dropped (Daniel), to finish the plan sooner:** step 4e's discussions (who reads
  the IMU, PicoA's layers, PicoB's reflexes, the IMU's rate) and step 4g (interfaces
  take what they use). The IMU stays at 416 Hz on PicoB.
  - Deferred ideas, not requirements for steps 7-9: read the IMU once in PicoB's
    main pipeline and separate recording from odometry; arrange PicoA as sense →
    world → decide → talk; consider one owner for motor-stop reasons; consider
    104 Hz sampling (with calibration timing and chip bump interrupts checked).
  - The interface proposal was to pass either a named piece of data read mostly
    whole, or a small input owned by the receiver; pipelines would pick the fields.
    Examples were a `drive_input_t` and watch's stationary flag. No speculative
    modules or pass-through layers were approved. The full discussion brief is in
    `doc/DATA_FLOW_PLAN.md` at commit `17b3983`.
- **Step 6 commit checks:** lint, host C tests, all 77 PC tests, PC typecheck and
  firmware build passed before committing. PicoA changes remain unflashed.
- **Architecture ideas restored as open proposals:** created
  `ARCHITECTURE_REFACTOR_PLAN.md`, separate from Step 7. It starts with PicoB's
  odometry distributing IMU data: read once in main, then hand samples to odometry
  and a separate recorder. Also retained PicoA's world-model boundaries, ownership
  of motor-stop reasons, and smaller receiver-owned inputs. No refactor approved
  or implemented; changing the IMU rate remains a separate behaviour decision.
- **Fresh-session handoff for step 7:** refreshed DATA_FLOW_PLAN's current versions,
  uncommitted/unflashed baseline, diagram counts and review rules. Removed completed
  work and old discussion briefs from its steps-left list; retained only current
  contracts, stored-data limits and remaining tests. Step 7 still needs Daniel's
  confirmation of LINE_MAP_PLAN's draft; no line-map code was started. A fresh
  review added the helper's hit/clearing caveat: beyond-range points must not make
  lines, and empty-zone clearing needs helper geometry, with tests for both.
- **4f, the link (both Picos, link version 6 → 7):** the wheel distances left the
  odometry report (45 → 37 B; nothing on PicoA read them; UART PicoB → PicoA ~4.9 →
  ~4.5 KB/s). One rule for IMU records PicoA can't place yet, on PicoA: `body` keeps a
  record only once PicoB has greeted with the same version and its clock is known;
  PicoB sends from the start. Looked at and kept: the report's time is its send time
  (~0.1° at a fast turn); PicoB's three messages stay separate.
- **4h, whole words in names** everywhere (both Picos and the PC; no wire bytes
  changed): `odom` → `odometry`, `msg` → `message`, `snap_*` → `snapshot`, `obs` →
  `observations`, `stats` → `statistics`, `seq` → `sequence`, and more; the store's
  `message_number`. Kept: acronyms, unit endings, outside names (Pico SDK, lwIP, the ULD).
- **For agent-run robot tests:** `robot report` answers with the robot's status
  printout; `robot map` gave the robot's raw cell bytes (layers G, L1, L2) with a
  `format`; the `##` text map left the robot and the PC.
- **pc/robot dependencies:** DuckDB 2, ESLint 10, typescript-eslint 8.72; TypeScript
  stays 6.0.3 (typescript-eslint takes nothing newer); `minimatch` forced to 11:
  `npm audit` clean.
- **4i, the measurement run, run by the agent** (boot `cc0e4e65`, moves 1-27): Daniel
  flashed and switched on; the agent used only `./robot`. `report`, `tof`, a 12 × 30°
  look round with pictures, `steer d20 r90 r-90 d-20`, each move's frames and imu,
  then a drive to a box, and a second look round from beside it. Results: all moves
  answered ok (the last "obstacle", as meant); nothing dropped or lost; link 7, WiFi
  -60 dBm, loop max 88 ms (vision 63), RAM free 51 KB, ToF 10.1-10.4 Hz; floor rows
  27 / 37 / ~60 cm (the ToF's 9 cm right). The box (~8 cm): seen at ~95 cm, on the
  map from ~45 cm; `check d40` said obstacle after 6 cm, the drive stopped after 7.
  Found: the waxed parquet reads as "no floor" beyond ~50 cm (decided: step 6 trusts
  "no floor" only up close); 30° turns turn ~31°; rows 1-3 of the right columns read
  ~31-37 cm everywhere (the robot itself in view, or crosstalk).
- **Step 5, the PC's cell map:** the robot's map code (`cell_map.c`, `tof_rays.c`,
  `house_map.c`, `tof_format.c`) in a helper program on the Mac
  (`pc/robot/native/cell_map_helper.c`, built with `cc` by the server), one per boot.
  - Changed from the plan: the map is built from the stored frames when read, not fed
    live: one path for live, after a restart and back in time, no race with ingest.
  - The page, `robot map` (`--robot`: the robot's own) and `robot check` use it.
    Gone: `worldPoint`, `RobotMap`'s lookups, check's copy of the stop rule; the
    `snapshot_zones` x, y, z columns (dropped on open; placed when read).
  - The stop rule moved from `behaviour.c` into `picoA/app/room.h` (Daniel's choice of
    three: one copy, kept two, or no `robot check`): the robot drives by it, the
    helper compiles it. The robot behaves the same, except that "nothing in the way"
    is now exact (it could come back a hair short in float math).
  - On boot `cc0e4e65` the PC's map and the robot's agree on ~98 % of known cells
    (the robot also maps while standing); at snapshot 15 `check d40` says obstacle
    after 6 cm, as the robot's own check did.
  - Found while checking: the helper's 32-bit answers made "nothing found" come back
    just under the limit, so `check` said obstacle on open floor. Fixed.
  - First review: going back in time replayed every frame (~0.8 s) and the page's
    timeline queued one replay per position; now the map is rebuilt only when frames
    must be taken out and the last 16 maps are kept (~60 ms). Also: one owner of "the
    map at snapshot n"; the page's ToF dots from the snapshot's own frame; tests for
    the dots, check on the right map, the whole-house tiles, back in time.
  - Second review: a helper dying mid-write could crash the server (its stdin's error
    unhandled); now an error for the caller. The helper's console lines are
    line-buffered; `room_gap_m` gives `behaviour.c`'s printed gaps. Kept: a drive of
    1 cm or less on open floor is refused as "obstacle" (older than step 5).
  - Reviews are run by a fresh subagent that reads the guide itself (AGENTS.md).

## 8 Nov 2026: step 4c re-review fixes; robot height 13 cm

- A fresh review of step 4c passed. Fixes: PicoB counts partial imu records dropped
  after a skipped sample (`imu_skipped` in STATUS, link version still 6; PicoA's
  `status` IMU line shows it); `run_tests.sh` runs `test_imu_path` and `test_vision`
  to a log so a failed assert fails the script; a routes test with real imu gaps
  (3 missing); comments (3605 µs; the gap count can't see records lost before the
  first or after the last stored).
- Robot height measured: 13 cm (was 12, before the PCB was raised).

## 7 Nov 2026: the IMU (data-flow rework, step 4c)

Step 4c of [DATA_FLOW_PLAN.md](DATA_FLOW_PLAN.md). Changes both Picos and the server
(link protocol 6, wire version 3: old firmware and the new server refuse each other;
flash both). Host tests only; no flash yet (one flash of both at the end of the
rework). **Training data starts here:** the IMU as it measured, 104 a second, during
every move.

- **PicoB `odometry`** averages each 4 IMU samples (416 a second) into one
  **imu_record** (104 a second): accel and gyro x, y, z as the sensor's own int16
  counts (±2 g, ±250 °/s), its own axes, nothing taken out (the gyro's bias neither),
  rounded to the nearest count with halves away from zero, stamped with the middle of
  its samples' times. The driver gives the raw counts (`imu_read(&sample, &counts)`),
  not floats turned back. The cost on PicoB's loop is tiny: 6 additions a sample and 6
  divisions every 4th (well under a microsecond each), one 16 B link message every
  9.6 ms; the peaks' 3 sines and cosines a sample are gone, so the loop got lighter.
- **`MSG_IMU`** (PicoB → PicoA, 16 B, one record each, sent once PicoA has greeted),
  link protocol 6. The UART from PicoB carries ~4.9 KB/s now (ODOM 2.6, IMU 2.3) of
  ~100.
- **PicoA `body`** turns each record's time into PicoA's clock as it arrives (the
  offset it already tracks from the ODOM reports; within 0.1 ms in the test, across
  both clocks' wraps) and keeps the newest 32 for `body_imu_take()`; records before
  the clock is known are dropped. `status` prints "IMU: N records from PicoB, M not
  taken in time".
- **`move` batches them**, not `link_pc` as the plan said: the IMU pipeline in
  `main.c` hands each record to `move_imu()`, which sends 10 to an **imu_batch** on
  bulk while a move runs, and the last one (however few) at the move's end. `move`
  already owns "only during a move", the counts and the move end; `link_pc` stays a
  pipe that knows no payload. Move end carries the batches sent and dropped (41 B);
  the console says "Turn 1: 35 ToF frames sent, 0 dropped; 40 imu batches sent, 0
  dropped".
- **The imu batch** (wire 0x11, bulk, droppable): move number 4 B, first time 4 B,
  period 2 B (µs), count 1 B, then 12 B a record (131 B for 10). Two fields beyond the
  plan's "first time, count": the **move number** (the PC files a batch under its
  move however late it comes: no guessing by time or order, as frames need) and the
  **period** (the records' real spacing, from the first and last record's times; the
  sensor's clock is not exactly 416 Hz). A gap (a record lost on the UART) or a step
  back in time starts a new batch, so a batch's records are always evenly spaced.
- **The peaks went:** odometry's jolt and tilt peaks, the odom report's fields (61
  → 45 B), `body_peaks_take()`, the status's jolt and tilt (49 → 33 B), `robot
  status`'s `safety`, the PC's `LivePose.jolt/tilt`, `live.peaks`, the `status`
  table's jolt and tilt columns, the CLI help's "jolt in g". PicoB's tilt stop
  (`drive.c`, pitch or roll beyond 15°) stays.
- **The PC:** `wire.ts` decodes and encodes the batch (golden bytes from the robot's
  `test_wire`); the `imu` table, one row per record (boot, move, its batch's message
  and place, time unwrapped by `boot.ts`, `ax`…`gz` raw); moves get `imu_sent`,
  `imu_dropped`. `robot frames <boot> <move>` says how many imu records the move has
  (and the time they cover at 104 a second, batches stored of sent, dropped, lost);
  **`robot imu <boot> <move> [--json]`** lists them (a separate read: the frames'
  output stays readable). The fake robot replays the batches. No migration:
  `robot2.duckdb` hasn't been written by a robot yet.
- **Tests:** `test_odometry` (averaging: rounding, sign, int16 limits, every axis;
  104 a second; time stamps across the wrap; raw counts; the newest 8 kept),
  `test_brain` (sent as made, in order, only once greeted; the odom report 45 B),
  `test_body` (PicoA's clock within 0.1 ms with drift and random delays, across both
  wraps; dropped before the clock is known; the newest 32 kept, the lost counted;
  wrong length), `test_move` (10 to a batch, the last 5 at the end, under the move's
  number; a lost record or a step back starts a new batch; a replaced move's batch
  under its own number; a refused move sends none; dropped and counted), `test_wire`
  (1 and 10 records, the limits, the period, wrong counts refused, the old status and
  move end refused); PC: the batch's golden bytes and errors, `boot.ts` (times across
  the wrap, a late batch), the store (round trip, a late batch, the wrap, a restart),
  `robot frames` / `robot imu` text and JSON, `ingest.ts` (a late batch on a new
  connection), the fake robot's replay with imu, `link.ts` events in order.
- **After the review (training data quality):** a sample skipped on PicoB (a slow
  loop) drops the partial record, so every record is 4 consecutive samples and the
  skip shows as a gap; PicoB's queue overflow is counted (`imu_lost` in STATUS, still
  link protocol 6: never shipped) and printed in PicoA's `status`; `robot frames`
  and `robot imu` count the records missing from the gaps in the stored times
  ("0 missing (gaps)"; JSON `imu_records_missing`); new tests: the gap's edges (0.5
  and 1.5 periods), a sensor 2 % slow (one batch, its own period), records while a
  move starts, a skipped sample, gaps on the PC (at a batch boundary and inside),
  the link's receive overrun (counted lost), and `test_imu_path`: PicoB's odometry
  and brain → the link → PicoA's body and move → the batches decoded, end to end.
- `tools/stack_depth.py`: `move.c:finish` now calls the action's end (no longer
  inlined into `end_now()`). Core 0 stack unchanged, 6.4 KB; RAM free ~51 KB
  (+0.8 KB for the records kept and the batch, −0.3 KB for the smaller odom reports).

## 7 Nov 2026: moves and frames (data-flow rework, step 4b)

Step 4b of [DATA_FLOW_PLAN.md](DATA_FLOW_PLAN.md). Changes PicoA and the server
(wire version 2, snapshot version 2: old firmware and the new server refuse each
other). Host tests only; no flash yet (one flash of both at the end of the rework).

- **`move`** (`picoA/app/move.{c,h}`, from `behaviour`'s start and end): each action
  is a move with phases start → still `pre_ms` → act → still `post_ms` → end. `post_ms`
  replaces the 300 ms settle (it is the settling: at least `post_ms` and PicoB still,
  at most 3 s). 200 ms each, set with `config pre_ms|post_ms <ms>` (0-2000) on the
  robot, `robot config pre_ms N` on the PC (queued). `behaviour` gives the act phase
  as three functions (begin, step, end), so `move` knows no action; a stop, PicoB
  lost, a safety stop end a move in any phase; a new one replaces it.
- **Decided while building:** one command is one move, so `robot steer r30 d50` is
  two moves, each still before and after; a go to (turn, then drive) is one move; a
  watch is a move. A move that can't start (blocked, already there) is numbered and
  sends its start and end at once, no frames (so the PC has a row per command).
- **Move start / move end** (control lane, never dropped): number, command, kind,
  parameter, time, still times; how it ended (the answer's end word), frames sent
  and dropped, the first and last frame number sent, moved, rotated. The end can
  overtake the move's last frames (they wait on bulk): the PC files them by frame
  number.
- **ToF frames** go over bulk only during a move, packed for the map use
  (`wire_encode_tof()`), dropped and counted per move when the lane is full. The
  console says "Move 12: 41 ToF frames sent, 0 dropped".
- **The snapshot's ToF section is a compact frame** (the snapshot use, its pose in
  it); the geometry section is gone (the PC has the boot's mounting). The back door
  went: `tof_raw()`, the public `tof_sensor_zone()`, `recorder.c`'s own declaration
  and `vl53.h` include. `robot tof` and the page's grid show one target per zone:
  distance, kind, signal, sigma, targets (no `distance_2`).
- **Gone:** `recorder` (and `recording on|off`, the status's recording flag, the UDP
  data stream on port 4212, `link_pc_datagram()`, `link_pc_wifi_status()`,
  `body_drive_sent()`), `test_recorder.c`, `tools/replay_map.c`,
  `tools/replay_snapshots.c`, `tools/replay.sh`; on the PC `recording.ts`,
  `decode.ts`, `import.ts`, `replay.ts`, `snapreplay.ts`, `frames.ts`,
  `viewer_api.ts`, the 3D take viewer (`viewer.html`, `viewer.js`, three.js), the
  takes page, the raw snapshot files. The UDP announcement stays. The boot id is
  made in `main.c`, the CRC is `common/crc32.h`. `test_map_replay.c` keeps its 7 cm
  data (it needed no tool).
- **PC:** a new DuckDB file, `recordings/robot2.duckdb` (`ROBOT_DB`, `RECORDINGS` in
  `.env`); the old `robot.duckdb` is never opened. `boot.ts`: per boot its id, its
  own copy of the mounting (stored with it; `place.ts` takes it, no module default),
  its messages numbered, its clock unwrapped into seconds since power-up. `store.ts`:
  boots, moves, frames, zones (row, col 1-8), status, snapshots (with their bytes),
  snapshot zones, the objects' tables; written as each message arrives (what comes
  meanwhile goes in the next write); a restarted server goes on with a boot's clock
  and moves. `ingest.ts` stores link.ts' events in order. `robot frames <boot>
  <move> [--json]`. `fakerobot.ts` replays a stored boot (`npm run fakerobot --
  <boot>`), then answers commands as moves. `npm run place-objects` uses each boot's
  mounting (`--from-file` after a calibration).
- **Tests:** `test_move` (phases with the fake clock: pre before the action drives,
  post the only settling, 0 ms, stops in pre and post, replaced, safety stop, PicoB
  lost, no start; the messages; frames only during a move, dropped and counted);
  `test_behaviour` runs every action through the real `move` (frames per move, none
  dropped, a blocked move's start and end); `test_commands` (config, recording
  refused); `test_snapshot` (the compact section); `test_wire` (move start and end, a
  tof frame at its limits in the golden bytes). PC: `boot.test.ts` (the clock from 30
  s before the wrap, three hours, first seen after the wrap, a server away for hours,
  frames under their move), `store.test.ts`, `robot frames` in `routes.test.ts`, the
  golden tof frame unpacked and packed again, moves and frames through `link.ts`, a
  stored boot replayed end to end into a second database.
- **Found while building:** test_behaviour's 25°/s walker overshot 4.8° at 15 Hz (its
  limit 4°) after the still times moved where the moves ended; the result hung on
  that to the 0.1° (known); see the review fixes below. Commands now answer each
  command's move before the next one runs.
- RAM free ~47 → ~52 KB (the recorder's buffers); core-0 stack unchanged (6.4 KB).
- **Review fixes:** a refused move (e.g. a blocked drive during a watch) made the PC
  file the watch's later frames under no move: move start now has a refused flag
  (22 B) and the PC keeps the running move open. The same boot's hello on a new
  connection keeps its boot as it is. `robot frames` says "N stored of M sent; K
  dropped on the robot; L lost (dropped connection)". The move record keeps how and
  the stop reason; the end word is made when sent (`move_wire_end()`). The walkers'
  watch test runs over 8 seeds, without the yaw-0 start: medians under the old limits
  (15°/s 1.6-1.7°, 25°/s 2.6-3.3°), single seeds up to 3.5° and 5.5° (limits 4° and
  6°). Tests added: frames during post, a store round trip across the clock's wrap
  with a server restart in it, `robot frames` with dropped and lost frames,
  `ingest.test.ts` (refused move, second hello).
- **Re-review fix:** commands answered only the last ended move, so a refused move and
  the running one ending in the same loop lost one answer (the PC would wait for
  ever). `move` now keeps the ended moves not yet taken (`move_next_ended()`, the
  last 8) and commands answers each, oldest first; tested in `test_move` and
  `test_commands`.

## 7 Nov 2026: framed messages (data-flow rework, step 4a)

Step 4a of [DATA_FLOW_PLAN.md](DATA_FLOW_PLAN.md). Changes PicoA and the server.
Host tests only; no flash yet (one flash of both at the end of the rework). Old
firmware and the new server (or the reverse) don't talk: each refuses the other
with a log line.

- **`wire`, on both sides** (`picoA/app/wire.{c,h}`, `pc/robot/src/wire.ts`): the
  envelope `[type 1 B][length 2 B][payload]` and every payload but the ToF frame's.
  One table each, the same numbers; the ToF types come from `tof_format`
  (`tof_format.ts` on the PC, the table only for now), and `wire_check()` finds a
  collision. `WIRE_VERSION` 1, in hello.
- **The messages:** hello, console (one line each), answer (was the done record;
  now binary: number, end code, pose, moved, rotated, goal, snapshot), status (was
  the pose line; still with PicoB's peaks until step 4c), map cleared (new, from
  `clear_map`), snapshot part (bulk; the snapshot itself unchanged), command (PC →
  robot; its number in the message, not `#n`), heartbeat (PC → robot; replaces the
  `'\0'` byte: the robot needs something every 2 s to know the server is there; not
  in the plan's table).
- **`link_pc`** (was `wifi_console`): WiFi, the announcement, TCP, two lanes.
  Control (16 KB) is sent first and never blocks: when full, the oldest console
  lines and statuses go (counted), answers never. Bulk (40 KB ring) is first in,
  first out, sent only while control is empty, ~5.6 KB unacknowledged at most;
  frames (from 4b) are dropped and counted when full and never take the last
  ~1.5 KB, so a snapshot part always gets in; a snapshot part waits. A lost
  connection drops bulk; the snapshot goes again whole. Messages go to TCP whole,
  so the lanes never cut into each other. Decided: never block the loop (it would
  starve PicoB's drive commands; PicoB stops after 250 ms).
- **The status is `link_pc`'s** (every 0.25 s, the WiFi signal its own; the robot's
  fields from `commands_status()`): `snapshot.c` no longer builds the pose line or
  takes PicoB's peaks (the plan's "overexposure" red flag).
- **Commands** come as messages (`link_received()`), not through stdin; USB lines
  still work. A command's snapshot is answered once every part has been handed to
  TCP on a connection still up, so on one connection its answer follows it. Lost
  after that, before the parts arrived: the answer comes on the next connection and
  the runner says the snapshot wasn't stored. Each bulk ticket holds its connection
  (`link_bulk_state()`: queued, sent, lost); a snapshot whose connection went before
  it counted as sent goes again whole.
- **Review fixes:** another version's hello of another length is refused for its
  version (not its length); the version refusal is noted once per robot address and
  version (it reconnects every few seconds); nothing is kept on the control lane
  while WiFi is off or unavailable; a hello TCP refuses closes the connection and the
  robot looks for the server again at once; a console line cut at 240 B inside a
  UTF-8 character reads as U+FFFD on the PC (accepted).
- **lwIP:** `TCP_SND_BUF` 8 → 16 segments (~23 KB), `MEM_SIZE` 32000 → 44000,
  `MEMP_NUM_TCP_SEG` 32 → 66 (`TCP_SND_QUEUELEN` 64); lwIP's sanity checks pass.
  RAM free ~101 → ~47 KB; core-0 stack unchanged (~6.5 KB).
- **PC:** `robot.ts` → `link.ts` (messages in, typed events out; connected only
  after a hello of the same version; `sendCommand(n, text)`); the runner, queue and
  answers unchanged but for that; `fakerobot.ts` speaks the wire (`FakeRobot`).
- **Tests:** `test_wire` (every message both ways, envelope errors, the golden
  bytes), `test_link_pc` (from `test_wifi_console`: hello first, lanes' order,
  pacing, drops and counts, a snapshot part never dropped, reconnecting, console
  under load, a server sending garbage), `test_commands` (new: answers, map cleared,
  status), `test_snapshot` (parts wait for room; sent again whole after a lost
  connection); on the PC `wire.test.ts`, `link.test.ts` (split and merged TCP
  chunks, another version refused), `fakerobot.test.ts` (end to end with the link
  and the runner). The golden bytes (`picoA/app/test/data/wire_golden.hex`) are
  checked in and both sides compare against them, so `npm test` needs no C build
  and any change on one side fails both until the file is written again
  (`build/test_wire --write`).

## 7 Nov 2026: the ToF pipeline on the robot (data-flow rework, step 3)

Step 3 of [DATA_FLOW_PLAN.md](DATA_FLOW_PLAN.md). Changes PicoA only. Host tests
only; no flash yet (one flash of both at the end of the rework).

- **New modules, with the plan's names** (`main.c` shows the flow: poll → stamp →
  pack and unpack per use → the map, watch):
  - `tof` (`tof_poll()` → `tof_frame_t`): the only reader of the ST ULD's results
    and status numbers. Takes the mounting's zone turn and the rate at
    `tof_init()`. Each frame carries its own period; the global
    `rangefinder_period_us()` is gone.
  - `pose_stamp()` (in `pose`) → `posed_frame_t`: the pose at the frame's middle,
    yaw wrapped to ±180°, the turn during the frame, still, pose known.
  - `tof_format`: pack and unpack per use; one format, compact, for map, watch
    and snapshot. Its header is 21 B, not the plan's 17: the period (2 B) and the
    turn (2 B), so readers need no global rate and no second pose. 277 B a frame.
  - `tof_rays`: the geometry half of `rangefinder`, and the verdict that was
    `judge()` in `cell_map.c` (obstacle, floor, unsure): it is about where a zone
    meets the floor, so the PC's helper and the line map can use it.
  - `watch` (`watch.h`): the one interface for watching. `motion_sense` became
    `watch`, `tof_motion` `watch_tof`, `camera_motion` `watch_camera`,
    `motion_obs_t` `watch_obs_t`.
- **Gone:** `rangefinder`, `surroundings`. The driver `drivers/tof.*` became
  `drivers/vl53.*` (`vl53_*`), so the name `tof` is the new module's.
- **One target per zone, everywhere:** the first with status 5, 6 or 9. The second
  sure target (the wall behind a leg) is no longer kept or mapped; replays of old
  recordings drop it too (`frames_file.h`, `npm run frames`).
- **The map and watch read each frame after packing and unpacking it** (whole cm;
  beyond 2.54 m only "at least 2.55 m": the map takes such a zone as free up to
  there, never a hit; a less sure one's passes weigh half, as its readings do).
- **Watch no longer sees movement beyond ~2.54 m:** someone at 2.7 m in front of a
  wall at 3.5 m reads "beyond" like the wall (host test: not seen; at 2.3 m seen).
  Daniel accepted it: watch keeps the 8-bit format for now and may get its own
  later. Watch's older host tests give the same output as before (their scenes
  move within 2.5 m).
- **The snapshot's ToF pose** is now the frame's stamp: yaw wrapped to ±180° (was
  odometry's unwrapped yaw); same moment as before (the frame's middle).
- **The verdict is the old judge's:** checked on 203,392 cases (every zone, lengths
  to 3 m, 7 pitches, the ToF at 9 and 7 cm). The map's ground-layer top is the
  verdict's floor top (one constant, `TOF_FLOOR_TOP_M`).
- **Left raw until step 4b** (marked in the code): the recording and the snapshot's
  ToF section still send the sensor's raw results (`tof_raw()`, all targets).
- **The map on the recorded scans** (`test_map_replay`, columns ≥ 10 % confident in
  the 6 × 6 m window; before → after). All objects are still found, nothing within
  30 cm, the cup still stops `f` at the same distance:

| Scan | blocked | overhang | no floor | drivable | open |
|---|---|---|---|---|---|
| 8f3159b3-2 | 136 → 90 | 48 → 35 | 274 → 273 | 118 → 124 | 469 → 474 |
| ace8afeb-2 | 46 → 43 | 22 → 17 | 141 → 141 | 46 → 48 | 487 → 488 |
| 123eef20-2 | 91 → 66 | 33 → 16 | 199 → 198 | 108 → 108 | 457 → 463 |
| 0558a0ee-2 | 140 → 105 | 32 → 26 | 261 → 263 | 155 → 162 | 541 → 546 |
| 0b9377b7-1 | 145 → 103 | 39 → 19 | 262 → 264 | 150 → 157 | 525 → 537 |

  Almost all of it is the second target: without it alone blocked is 86 / 43 / 61 /
  101 / 106; packing adds or removes a few (cm rounding). The lost columns are the
  bands behind walls and objects that only second targets painted (TODO had them
  as "fine for now"). Per object, cells found: cupboard 12 → 10, 10 → 7, 15 → 11 in
  scans 3-5; chair 9 → 8 in scans 4-5; cup and box unchanged.
- **Simulated rooms** (`test_cell_map`, `test_behaviour`) through packing: the same
  results as before (the empty room's drivable 111 → 116 within 0.8 m).
- **Tests added:** `test_tof` (status choice 5/6/9 first, 12/14 skipped, a valid
  status without a distance, negative distances, unsure, nothing, targets capped at
  4, zone turns, each frame's period), `test_tof_rays` (geometry and verdicts at 9
  and 7 cm, pitch, the margin, the old judge), `test_tof_format` (0, 1, 254, 255,
  beyond, caps, pose limits, yaw wrap, refusing a wrong length, the table, 1000
  random frames), `test_pose` (the stamp; no turn past the extrapolation limit),
  `test_watch` (stamp → pack → watch at 15, 10 and mixed rates, across ±180°),
  `test_watch_tof` (beyond 2.54 m not seen, a floor zone's "beyond" ignored),
  `test_cell_map` (a hand-made posed frame; the same map through pack and unpack,
  byte for byte; "nothing" frees 1 m; "beyond" free to 2.55 m, never a hit; less
  sure passes weigh half).
- **RAM** ~1.8 KB less free (~101 KB; the pipeline's frames are static). Stack
  unchanged: core 0 ~6.5 KB worst case.

## 7 Nov 2026: the ToF at 10 Hz, a setting (data-flow rework, step 2)

Step 2 of [DATA_FLOW_PLAN.md](DATA_FLOW_PLAN.md). Changes PicoA only. Host tests
only; no flash yet (one flash of both at the end of the rework).

- **The rate is a setting of `rangefinder`:** `rangefinder_init(hz)` (1-15, else
  false and nothing changes; `surroundings_init()` passes `RANGEFINDER_DEFAULT_HZ`,
  10) and `rangefinder_period_us()` (the active rate's period; 10 Hz's before a
  start). Called again it only restarts the sensor at the new rate (the firmware
  is uploaded once, ~2 s), so watching can ask for another one later; refused, by
  it or the sensor, the active rate stays. `status` prints "ToF: 10 Hz set, N
  frames a second" (over the last 16). `RANGEFINDER_HZ` is gone: the frame's middle time
  (`rangefinder.c`), the turn during a frame (`motion_sense.c`) and `tof_motion`
  use the period.
- **Watching's frame counts are times now**, chosen to keep 15 Hz as it was:

| What | Was (frames at 15 Hz) | Now (time) | Frames at 10 Hz |
|---|---|---|---|
| Turning (`tof_motion`) | more than 1° in a frame | faster than 15°/s | 1.5° in a frame |
| Slack for the frame's time | 0.15 of the frame's turn | 10 ms of turn | 0.10 |
| A bin raised after farther readings | 150 (`10 × RANGEFINDER_HZ`) | 10 s | 100 |
| Closer but steady: it has stopped | 15 (`1 × RANGEFINDER_HZ`) | 1 s | 10 |
| Tracker's history for the angular speed | the last 12 sightings (~0.8 s) | the last 0.75 s (at most 16) | ~8 |

- **Kept as frame counts:** the change grid's "2 of the last 4 frames next to
  another cell, or 3 alone", and "a nearer reading gone for 4 frames is a surface
  seen now and then". They say how many readings must agree against noise, not
  how long; the camera (~15/s) shares the grid. So the window is 0.4 s at 10 Hz
  (0.27 s at 15): a person stepping in is found after 2 frames, 0.2 s (was 0.13 s).
  Already times, unchanged: the tracker's 0.15 s before an angular speed, lost
  after 0.5 s; behaviour's follow fit (0.5 s) and gap (0.3 s).
- **The tracker's history drops old sightings by time**, so after missed frames it
  keeps fewer than before, even at 15 Hz (was: the last 12 sightings, however old;
  with gaps they reached further back).
- **The map and the loop:** a frame now comes every 100 ms, not 66 ms: the map's
  worst frame (~27 ms) takes less of the loop; the start-up turn gives 2/3 the
  frames (`test_cell_map` now scans at 10 frames a second: same results except a
  few columns either way; the 30 × 40 cm hole shows 2 of 12 columns drivable, was
  0; known as a limit).
- **Tests, the rate:** `test_rangefinder`: the default, 1-15 only, a rate refused by
  it or by the sensor changes nothing, the firmware uploaded once, the period and
  the frame's time at 10 and 15 Hz, the frames a second for `status`. The fake
  ToF refuses rates the real one refuses, and can refuse any.
- **Tests, watching at both rates:** `test_tof_motion` and `test_tracker` run every
  test at 15 and at 10 Hz (a box still after 1.1 / 1.2 s, the hand, the turns: the
  same). New: 14°/s is not turning, 16°/s is; the frame's time 10 ms off while
  turning at 1.5 rad/s: no movement; 15 → 10 Hz while watching (no restart): no
  movement for a minute, a box still after 1 s, the wall back after 10 s; the
  tracker's speed is 0 until 0.15 s of history, then from the last 0.75 s only.
  New `test_motion_sense`: a 30°/s turn reads 30°/s at both rates (a stub for the
  timer registers, `stubs/hardware/structs/timer.h`).
- **Tests, the whole robot:** `test_behaviour` and `test_cell_map` run at 10 Hz and
  again at 15 (`-DTOF_HZ=15`). `test_cell_map` at 15 gives exactly the old output.
  `test_behaviour`'s watching (its sighting delay is now half a period + 2.5 ms,
  was 40 ms):

| Walker | 10 Hz | 15 Hz | Before (15 Hz) |
|---|---|---|---|
| 15°/s: behind at the end | 2.2° | 1.6° | 0.8° |
| 25°/s: overshoot | 1.5° | 2.5° | 3.0° |
| 40°/s: turned before it got away | +14° | +19° | +19° |

- **Tests, recording:** `test_recorder` frames 100 ms apart (its two odometry
  reports moved between the frames so the PC still places both).
- **Found on the way (test fixtures, not behaviour):** in `test_tof_motion` a far
  zone empty in both first frames after a restart makes a later reading a "target
  where nothing was" (rightly movement; the random draws at 10 Hz hit it): the
  fixture now reads it in the first frame. The hand waves one column every 2
  frames at both rates; at other speeds it is mostly not seen, at both rates
  ([TODO.md](TODO.md), "Movement and watching", with the door case and the
  tracker's overshoot). The tracker's angular speed
  halfway through a 40°/s walk is noisier at 10 Hz (fewer frames: 31-40°/s over
  20 seeds, 35-41 at 15); its limit there is 10°/s (8 at 15).
- **Old data stays 15 Hz:** `replay_snapshots.c` starts the fake sensor at 15 and
  steps 1/15 s, as the frames were recorded. The viewer plays a take at its frames'
  own times (was a fixed 15/s; a gap between takes waits 1 s at most).

## 7 Nov 2026: the mounting in one file; the PCB 2 cm higher (data-flow rework, step 1)

Step 1 of [DATA_FLOW_PLAN.md](DATA_FLOW_PLAN.md). Changes both Picos: PicoA (the
rays, the camera's f) and PicoB (`odom_init()` takes the IMU's axes). Host tests
only; no flash yet (one flash of both at the end of the rework).

- **`common/mounting.json`** holds where the sensors sit: the ToF (9 cm up, was 7;
  3.2 cm ahead, 2.6 cm right; zones of 5.625°, turned 90° on the PCB), the camera
  (10.8 cm up, was 8.8; 2.5 cm ahead, 0.5 cm right; f 188 px; tilt 0°, was −1.86°:
  Daniel, the camera was knocked, calibrated later), the IMU's axes (as PicoB turned
  them: 180° about z).
- **Firmware:** CMake reads it at configure time (`common/mounting.cmake`, again when
  it changes) and writes `robot_mounting.h` (`ROBOT_MOUNTING`, type `mounting_t` in
  `common/mounting.h`). Only `main.c` includes it: PicoA passes it to
  `rangefinder_rays_init()` (rays, origin, zone angle, the zone grid's turn, floor
  limits; without it `rangefinder_init()` fails, so "ToF sensor not working" shows)
  and `camera_motion_init()` (f; false and every frame unused if the picture size
  or f is wrong; main.c says so); PicoB to
  `odom_init()` (the IMU's axes, now a matrix). Gone: `SENSOR_X_M/Y/Z`, `ZONE_RAD`
  (`rangefinder.c`), `HALF_ZONE_RAD` (`tof_motion.c`), `FOCAL_PX` (`camera_motion.c`).
- **PC:** `mounting.ts` (`loadMounting()`: reads and checks the file, a missing field
  named); `place.ts` takes the camera from it; `GET /api/mounting` for the page's
  view cone (was a copy in `app.js`). The prompts say 10.8 cm (prompt version 6; a
  test checks they say the mounting's height). The viewer's fallback for takes
  without a GEOMETRY record is named as the old 7 cm one.
- **Old data stays 7 cm:** `test_map_replay` and the replay tools (`replay_map.c`,
  `replay_snapshots.c`) pass `MOUNTING_BEFORE_LIFT` (`picoA/app/test/`); the five
  recorded scans give the same results as before. `npm run place-objects` would
  place the old boots' boxes with the new camera height.
- **Tests:** `test_mounting` (the header holds the file's numbers, read on its own);
  `run_tests.sh` checks the firmware's header is the same as the host's, and that a
  missing or wrong field (a string, turn 45, a matrix entry 2, 160.5 or 0 pixels, a
  height of 0) stops CMake, naming it; `test_rangefinder`
  (where rows 5-8 meet the floor at 7 and 9 cm, the floor limits, the zone turns
  0 / 90 / 180); `test_odometry` (the IMU's axes); `mounting.test.ts`;
  `place.test.ts` (the file's camera numbers, each field from its own).

**The map's numbers at 9 cm** (computed; cell_map.c, rangefinder.c):

| Number | Depends on the ToF's height? | At 9 cm |
|---|---|---|
| Bands G −7…+3, L1 3-13, L2 13-23 cm | no: heights above the floor, set by what the robot drives over (< 3 cm) and its height. The ToF is in L1 at 7 and at 9 cm | kept |
| `G_BOTTOM_M` −0.07 | no: G's top (3 cm) minus one layer | kept |
| `FOOT_M` 0.15 | no: where the robot stands (its corners are ~15 cm from the centre) | kept. But the floor is now first seen ~25 cm ahead (row 8's lower edge, was ~20): standing still, 15-25 cm ahead stays unknown (step 6's floor-first fills it) |
| `L2_BLIND_M` 0.25 | it gets smaller: row 1's top rays reach 13 cm ~12 cm from the centre, ahead (was ~17; `test_rangefinder`). Behind and beside the robot no zone sees L2 at any height (checked for every upward ray) | kept: still never seen there, and any reading overrides the weak "free" |
| `DROP_SHARE` 1.15 | no: a share; the limit itself is computed from the height | kept; limits now row 8 36 cm, row 7 53, row 6 106 (were 28 / 41 / 82) |
| `FIRST_FLOOR_ROW` (rows 5-8) | no: angles only | kept |
| The floor margin 0.9, judging a reading | no: a share of where the cone meets the floor, computed from the height | kept |

So nothing changed in `cell_map.c`. One simulated test moved: a table top at 15-20 cm,
6 cm above the ToF now, seen from 0.6 m is all blocked, none overhang (row 4 grazes
its underside where row 3 sees its edge). The test's table is now 16-21 cm (7 cm
above the ToF; 4-8 of its front columns overhang over 40 noise seeds); the 15-20 cm
case is written down as known. Both stop `drive`, so nothing the robot does changes.

**The robot's height (12 cm):** not changed. If the PCB is the robot's top, it is
now ~14 cm, above L1 (13 cm). That changes nothing the robot does (`drive` stops for
L1 and L2 alike); only "L1: what blocks the 12 cm robot" might be wrong. Daniel to
measure.

## 18 Oct 2026: Qwen 3.8 tried, Gemma 4 31B kept

Snapshots 1-42 of boot 202610181635 (Daniel looked at the boxes on the page):

| Model | Boxes | Time per picture (no thinking) |
|---|---|---|
| `qwen-3.8-27b` | more objects, boxes off | 4-18 s |
| `gemma-4-26b` | as before | ~1 s |
| `gemma-4-31b` | best of the local ones, more reliable than 26b | 2-9 s |

Best of all: Opus 5.5 (through `robot detect_save`), but it isn't a local model.

- Daniel uses `gemma-4-31b` from now on for `robot detect` (`MODEL` in `pc/robot/.env`; the code's
  default stays `gemma-4-26b`).
- Without thinking the boxes were better than with it (Qwen).
- Qwen sees our 160 × 120 picture as 20 tokens, too coarse for boxes; llama.cpp asks
  for at least 1024 (`--image-min-tokens 1024`). That option also applies to Gemma 4
  and crashes it (its picture no longer fits the 512-token batch), so it is only a
  comment in `~/run-llama-router.sh`.
- Saved now: Gemma 31B for snapshots 2-31, Qwen for 1 and 32-42.

## 18 Oct 2026: a thinking budget for robot detect

Qwen 3.8 thought for minutes on one picture (4,000 tokens and still going at about 25
a second). `robot detect` now sends a thinking limit with each request (llama.cpp's
`thinking_budget_tokens`): `REASONING_BUDGET` in `pc/robot/.env` (2000), or
`--reasoning-budget=N` for one run (-1: no limit). When it runs out, llama.cpp ends the
thinking and the model answers. Saved with the run (`reasoning_budget`, shown by
`robot objects`). Checked with Qwen: the thinking stopped at ~2000 tokens, then the tool
call.

Also: the router (`~/run-llama-router.sh`) had no context size, so each model took its
full one; Qwen's 262k ran the Mac out of GPU memory. Now `-c 200000` for every model,
and no `-np 4` (llama.cpp picks the slots; they share the 200k).

## 18 Oct 2026: a prompt for Qwen

`system_prompt.md` is now `system_prompt_gemma4.md`, unchanged. New:
`system_prompt_qwen.md`, the same but with x first, only its example shows the order,
and in the picture's pixels (160 × 120) instead of a 0-1000 grid (Daniel). The model's
name in `MODEL` picks the prompt (`gemma…` or `qwen…`; another name: `robot detect`
says so). Qwen's boxes are turned y first and scaled to 0-1000 before they are checked
and saved, so the database stays as it was. Prompt version
stays 5; the saved model name tells the two apart. Not run against Qwen yet.

## 18 Oct 2026: settings in pc/robot/.env

`npm start` reads `pc/robot/.env` if there is one (`node --env-file-if-exists`), e.g.
`MODEL=qwen-3.8-27b` for `robot detect`. `.env` is not in git; `.env.example` shows
the settings with their defaults (`MODEL=gemma-4-26b`).

## 18 Oct 2026: boot folders named by date

The folders under `pc/robot/recordings/` (`camera/`, `map/`) are named `YYYYMMDDHHMM`
instead of the robot's random boot id (`boot_folders.ts`, ARCHITECTURE.md). The robot
still sends its boot id; `recordings/boots.json` maps it to the folder name, and the
database keeps the boot id. The existing boots were named once by a script: boots with
pictures by the first picture's file time, the 7 with only recordings (0558a0ee,
0b9377b7, 87aa43f1, 54564d43, and 8f3159b3, ace8afeb, 123eef20 from the oldest files
without the boot id in their name) by their `.rec` file's start time. The raw files stay
as they were. The page's Boot dropdown shows the folder name and the snapshot count
(the date is in the name); the takes page and the 3D viewer show a take as
`<folder>-<n>`. Decided with Daniel: no special case for two boots in the
same minute (an error).

## 18 Oct 2026: boxes from an outside agent

`robot detect_save <n> --by=<name> '<json>'` (OBJECTS_PLAN.md, "Boxes from an outside
agent"): an agent outside the server reads `robot camera n`, finds the boxes itself
and saves them. `robot detect` keeps its `report_objects` tool call and now saves
through the same code. The CLI passes `--name=value` as a query value. Decided with
Daniel: named after detect; n required; newest boot only; no command for the rules.
Host tests pass; not run against the server yet.

## 18 Oct 2026: the firmware's camera focal length

`FOCAL_PX` in `picoA/app/camera_motion.c` is 188, was 160 (from the table's width,
OBJECTS_PLAN.md). It only sets the bearings of the camera's movement blobs, which are
only printed in the log while watching; the robot turns by the ToF alone. Not tested
on the robot.

New: [CAMERA_PARAMS.md](CAMERA_PARAMS.md) and [TOF_PARAMS.md](TOF_PARAMS.md), each
sensor's numbers next to its data sheet's. Fixed in the docs: the camera is subsampled
by 4 with no binning (binning gave stripes), not "subsampled and binned". Our f (188
px, 2.71 mm) is close to Arducam's 2.59 mm, not to its 64° diagonal; most likely the
lens's barrel distortion, not checked. The objects plan's next phase: the ToF gives
the distance; the bottom edge from the pixels and the tilt calibrating itself are a
dead path (Daniel).

## 17 Oct 2026: objects from the camera, first step

Planned in [OBJECTS_PLAN.md](OBJECTS_PLAN.md) with Daniel; inspiration in
[inspiration/](inspiration/). The robot server moved from port 8080 to 8081 (8080 is
the local model server now). Daniel measured the camera again: 8.8 cm up, 2.5 cm
ahead of the centre, 0.5 cm right; maybe a few degrees off level.

Checked first: Gemma 4 gives boxes as `[ymin, xmin, ymax, xmax]` on 0-1000 (Google's
Gemma docs); the camera's field of view isn't settled by the data sheets (DFOV 64°
gives 53.1° across, the 2.59 mm focal length 48°; the inspiration doc's 51.2° split
64° wrongly). Tried by hand on snapshot 31 of boot 7a587226: llama.cpp's router
passes tool calls through; with thinking ~14 s, without ~1 s (but the sofa missed).
A sofa's bottom edge sits on the horizon at any distance: its front doesn't touch
the floor, so the prompt asks for where the legs or base meet it.

Built: `robot detect [n]` and `robot objects [n]`, the tables, the overlays on the
page (ARCHITECTURE.md, the PC, `objects/`). The first real run (snapshot 31, 13.8 s):
the pouf as `object` at 229 cm and 94 cm wide; the ToF zones on it read 126-143 cm.
So the camera looks ~2-3° further down than the pose says.

Calibrated the same day, from the floor contacts read from the pixels (not the
model's boxes): the pouf in snapshot 31 (ToF ~124 cm, 35.5 cm high over 52 rows)
and the table in snapshot 1 (Daniel: 178-179 cm). The lens is f 180 px (~48°
across, as its 2.59 mm says), the camera looks 1.8° further down than the robot's
pitch (−1.78° and −1.88° from the two). After: the pouf at 131 cm, 48 cm wide. The
table still at 340 cm instead of ~185: the model put its bottom edge 3.6 px too
high. At 2 m one pixel is ~25 cm, one degree of tilt ~60-130 cm. So no more
calibration by hand: next, the bottom edge from the pixels, the ToF's distance
(objects marked ToF verified and moved), and the tilt calibrating itself
(OBJECTS_PLAN.md). The ToF's position measured again: 3.2 cm ahead of the centre,
2.6 cm right (was 2.5 and 3 in the firmware); the empty-room map test counted the
wall cells on one side of a cell boundary only and failed by luck with the new
position (15 of 20); it now counts either side (20 of 20 with both positions).

## 14 Oct 2026: the command API and the `robot` CLI

Later the same day, after Daniel tried it: the answers became JSON with the same
fields every time (`command` as typed, `result`, `why`, `pose`, `moved` and
`rotated` for every move, `snapshot`), no ids and no "queued" lines; an obstacle
stop is its own result, not a failure. Each action became its own command (`robot
snap`, `stop`, `clear_map`, `recording`, `mode`); `steer` takes only the moves, and
the snap after each move is a setting (`robot config auto_snap`). `status` is only
the robot now; the old snapshot summary went. `tof` gives one matrix per reading,
`light` lux, CIE and rgb (the colour name was made up and went). The robot's done
record says `rotated` too. Camera pictures moved to `recordings/camera/`, map
pictures go to `recordings/map/` (a snapshot is more than its picture). The text
map's readability and a labelled PNG of the whole map are open (CLI_API_PLAN.md).

Built from [CLI_API_PLAN.md](CLI_API_PLAN.md), so an AI agent can steer the robot
and read what it saw. The keys went: PicoA takes one command per line (drive,
rotate, goto, watch, snapshot, clear_map, recording, mode, stop, status), numbered
by the server, and answers each with a done record when it has ended; every action
ends exactly once, also when it can't start. Snapshots come only when a command
asks (the API asks after every move) and when a server connects; the robot starts
in manual. The scan (now `r390`), record 5 s, the direction switch, WiFi, help and
the text prints are gone. PicoB measures the largest jolt (gravity taken out) and
tilt between reports (link version 5); the pose line carries them, with recording
on/off, and the server stores every pose line: the path driven, on the map.

The server's API (`pc/robot/src/api/`, Hono, under `/api/robot/`) has one queue for
the page and the CLI; anything that doesn't end ok empties it. The page steers
through it (boxes for drive, rotate and watch; the map click is a goto), and its
WebSocket only brings the log, which shows everyone's commands and answers. Reads:
status, snap, light, features, tof, camera, map (60 × 60 characters, or a PNG),
log, queue; `--check` says what d, r and g would do on the newest map, with the
robot's own obstacle check in TypeScript, tested against the C one on the same map.
Found on the way: done in floats, "nothing in the way" can come out a hair short of
the distance asked (16 % of the steps of a simulated drive), so the check asks
whether anything was found instead of comparing the two. The robot's own flag is
set at the end of a move, when what is left is already ≤ 0, so it isn't hit.

## 13 Oct 2026: second drive (boot 5b0d72ab)

With the floor fix and the connection changes: "the ground feels more solid now
and the legs are still detected well"; no "nothing from the robot" notes, no
dropped connection (30 takes, 0-6 % datagrams lost). Found: the scan at snapshot
25 cleared a diagonal wall at (-7, 262)-(28, 288) cm. Every take measures that
wall's surface at the same place (no drift); scan 24 saw it at ~19°, and its rays
slid along it through the free corners of the wall's cells, ending further along:
22-25 frames passed those cells, 0-2 hit them, and 3 in a row clear a cell. The
old code does the same (7 → 1 columns in a replay of that scan).
Tried and dropped: a pass clears an occupied cell only within 3 cm of its middle.
The wall then kept 7 of its 9 steps of 10 cm through that scan (instead of 3-5), but
someone walking past a standing robot stayed on the map for good (no ray from there
went through the middle of one of their cells). At the wall's (28, 288) end the scan's
rays went through the cells' middles and 24 readings ended ~15 cm behind the wall, at
about (36, 304) cm, a spot no other position saw: the wall may end earlier there, or
that scan's heading was a few degrees off (not settled).
Also: when the robot connected, the page kept showing the previous drive's map
until an action: it switched to a new boot only while "live" was ticked, and
browsing the old drive had unticked it. Now a new boot's first snapshot always
takes over the page and ticks "live" again. Later the "live" checkbox went: the page
is live on the newest snapshot of the newest boot, and the snapshot row keeps its
title and slider in place (1/3 and 2/3 of the panel, so the slider doesn't shift as
the number changes; the checkbox had made the panel scroll sideways).

## 13 Oct 2026: the floor layer adds up its rays again

Daniel saw on the 3D map that the robot had driven over ground not marked as
floor, while on the 2D page it always drove through green cells. Both were right:
of the 128 cells the go-tos drove over, 9 were "no floor" in the snapshot before
the drive and none right after, but 49 by the last snapshot. Frames from
elsewhere overturned floor the robot had stood on. The cause was the morning's map
change: the ground layer took the strongest ray too, so the few steep rays of a
reading that end a little below the floor (one length for all 9 rays) outweighed
the rays that hit it. The ground layer adds up its rays again, as before (q over 9
rays' worth). Replay of the drive (boot 31bcd26e): "no floor" columns 810 → 408
(old code 275); of the 109 cells under the robot's path 7 end as "no floor" (41
before, 0 with the old code). The rest of the difference is the per-target status:
floor zones reading "beyond the floor" (glossy floor reflections) count fully now.
Walls, objects and legs unchanged (443 blocked, 83 overhang; snapshot 35: `f`
stops at 43 cm). Also: a detection too far to weigh anything (beyond ~2.7 m) no
longer keeps that frame's passes out of its cells. The per-frame arrays are 16-bit
again (the RAM saving of the morning is gone).

Also from the replay: blocked or overhang columns ≥ 1 m from where the robot drove
are 276 (old code 16), mostly the second targets: 38 % of readings have one,
mostly 0.5-1.5 m behind the first, and behind a wall nothing ever clears them
(bands up to ~8 cells deep). Daniel keeps them: the thick walls don't bother him.

## 13 Oct 2026: a drive with the new map; the server stops dropping a slow robot

Daniel's drive (boot 31bcd26e, recording on, 27 takes: 7 scans and 20 go-to clicks,
three of them stopped by an obstacle): "the map looks a lot more solid now, small
obstacles are detected". The room was rearranged and the route different from 12
Oct: no 1-to-1 comparison with that drive; the replay of this one, old map code
against new, is still to do.

The one problem: from 8:42:41 to 8:43:44 the server dropped the robot 7 times
("robot silent for 6 s"), each new connection lasting 6-8 s; then it worked again.
The recording shows why. The signal was fine (-48…-74 dBm) and the robot heard the
server's `\0` at least every 2 s, but at the start of take 7 (the first after the
drops) 11.4 KB sat unacknowledged for ~2 s with the congestion window halved and
the server's window wide open: packets from the robot were being lost, not a busy
server. TCP then waits longer between tries, and nothing arrived for 6 s. Each
drop made it worse: on the new connection the robot first sent its kept text and
the whole snapshot again (31-40 KB), the pose records queued behind it on the
same stream, and 6 s later it was dropped again. The cut pose records ("ual -",
"775.0 manual -") came from those drops. Daniel: a slow link isn't a silent robot,
so say what is true, and why a separate heartbeat? Changed:
- **The server** says after 6 s "nothing from the robot for N s; the connection is
  open (a slow link, or the robot is gone)" (log, and an amber status pill counting
  up), and "data from the robot again, after N s"; it closes only after 30 s.
- **The robot** closes only after 30 s without the server's `\0` too, and sends no
  heartbeat: the pose record (4 a second) carries the signal and says it's there.
- **Snapshots are paced:** at most two chunks (2.8 KB) unacknowledged when the next
  is added, so a pose record waits behind no more than that (before: up to 11 KB,
  lwIP's whole send buffer).
Host tests: a quiet server kept 30 s, then dropped; at most two chunks in flight;
the signal in the pose record; on the server, nothing for a while reported, data
again, then closed. Robot test: README "A slow link".

## 13 Oct 2026: the map: thin legs (snapshot 35)

Snapshot 35 of 12 Oct carries the VL53 frame, its pose and the map, so the robot's
`cell_map.c` was run on that one frame on the Mac (no full telemetry of that drive).
**Why the legs were missed:** leg 1 (row 4 col 2, 537 mm, status 9) put 2.95 rays'
worth of hits into its L1 cell against 18.3 of passes. Six neighbouring zones' rays
went through the same 10 cm cell beside the leg, below its top, to the wall about
1.5 m behind. The cell was judged free, and the cells were "free 15" on the
robot's map. Leg 2's L2 cell (row 3 col 3, 647 mm, status 5) won its frame (8.8
against 6.8) but only added a doubt. Two more things made it worse: a reading's
hits were split by how its 9 rays happened to fall into cells (leg 1: 6 in one
cell, 3 in the next; a 5/4 split could never have overturned a free cell), and
every reading's weight came from its zone's *first* target's status. That first
target is mostly the sensor's echo at ~30 cm (status 12 or 14): nearly every reading
counted half.

Discussed with Daniel and built:
- **A detection beats the passes beside it:** a cell a detection marks gets no
  passes in that frame.
- **A detection marks every cell its rays end in, as sure as the whole reading**
  (closeness × status), not by its rays' shares. Passes also count the strongest
  ray, not the sum (summed, many weak far rays wiped the walls), and as sure as
  where the ray leaves the cell (from where it enters, a pass beat a hit in the same
  cell by a hair at every tie: walls 6 of 20). A cell's q is now as sure as the
  best reading in it, `max(H + P, 1)` instead of 9 rays. The per-frame arrays are
  8-bit: ~21 KB of RAM freed.
- **The second target:** the rangefinder keeps the next sure target behind the
  first (the wall behind a leg), and it is detected the same way. Each target has
  its own status now. The frames export (`npm run frames`) adds the second targets
  (64 more pairs per line; old files still read). The recorded scans in
  `picoA/app/test/data` were exported again.
- **The hit height is kept while a cell is doubted,** not only while occupied: rays
  passing over a low box before it was detected kept clearing it (the 7 cm box
  test: 2 of 4).
- Tried and dropped: "a detection already explained by an occupied cell in its
  footprint marks only that cell", meant to keep a wall seen up close thin when
  driving away. It lost the hallway box (an occupied cell in front of the box's
  face explained its readings away), and without it the drive-away test doesn't
  thicken the wall anyway (8 columns before, 8 after): far readings are under
  q 0.3 and need 3 frames in a row. Also dropped: "an obstacle verdict replaces a
  free cell at once", because it would let one frame's blip into the long-term map.

Results: on snapshot 35's frame with the robot's map as it was, three frames like
it make both legs' cells occupied (leg 1 at 7/15 in both its cells, leg 2 15/15 in
L2, an overhang). `f` from where the robot stood then stops at 43 cm instead of
driving 147 cm. New host tests: a 2 cm leg driven at from 2 m, on a cell line and
in a cell's middle, blocked, `f` stops at 50 cm; a wall seen from 40 cm doesn't
thicken when the robot drives away. All five recorded scans find the cup, box,
chair and cupboard. Scans 4-5 now use scan 3's chair region: same start, and the
chair's base is mapped at −75…−95 cm, outside their old 2-cell region at −60…−70
cm. The old map code with the corrected status loses the cup in scan 1 (`f` would
go 150 cm); the new code finds it. The watch test's 25°/s walker overshot 3.6° (its
known 1-4° spread: the map moved an earlier stop by 2 mm); its limit is now 4°.
Robot test: README "Thin legs on the map".

## 13 Oct 2026: viewer, a shorter snapshot header

The side panel's snapshot header is one line, "Snapshot #33", beside the timeline;
why, the last action and how it ended, the mode, what ran and when it arrived moved
to "About the snapshot" at the bottom (the boot and the date are in the Boot
dropdown already).

## 12 Oct 2026: first run with the viewer (boot 22a46c41)

Daniel drove the robot around the room for ~20 min, almost only by clicking on the
map in manual mode, with a scan now and then: 53 snapshots, 16 tiles of the
whole-house map. Go to arrived within 0-1 cm by odometry every time; one stopped
before an obstacle as it should. Looked good in general. Found: **the map misses
thin legs** (snapshot 35: the VL53 saw legs at 54 and 65 cm, the map has those
columns drivable at full confidence; TODO.md, Next); vision takes ~60 ms a frame,
not ≤ 25; the server dropped the robot twice for 6 s of silence; a cut pose record
showed as text after the reconnect.

## 12 Oct 2026: built: snapshots, the viewer that steers, the moving map, modes, go to, camera features

The five steps agreed below, built in one go and tested on the Mac; nothing on the
robot yet (README: the new robot tests).
- **Snapshots** (`snapshot.c`): ~31 KB after every action, on `S` and for a new
  server, over the console's TCP connection in chunks between the text
  (`wifi_console`), sent again whole after a lost connection; `"\001pose …"` 4 times a
  second. The colour sensor's driver now hands out readings (the bring-up builds
  its USB packet itself) and the app reads it; the camera driver gives the last
  frame to other readers (`camera_last_frame()`). The recorder's ToF and geometry
  layouts are shared, so the PC parses them with the same code.
- **The map follows the robot** (`cell_map_follow()`), by 2 m tiles, over the new
  **whole-house map** (`house_map`, 4-bit columns, 100 tiles); queries outside the
  window read the whole-house map. Replaying the 11 Oct drive (boot 54564d43)
  through it, the window scrolled out and back as the robot went 1.7 m to the left
  and returned. One thing learned on the way: a zone with nothing in range clears
  only 1 m, so a removed box is erased only where a wall behind it gives rays to
  pass (the hallway test needed an end wall).
- **Modes** idle and manual (`mode`); space goes to idle, an action key to manual.
- **Go to** (`behaviour_goto()`): turn, drive, steer, stop at the point or 15 cm
  before an obstacle; at most 3 m; host-tested to < 1 cm in the simulated room.
- **Camera features V1** (`vision`): FAST-9 + Shi-Tomasi, ZNCC coarse to fine,
  Lucas-Kanade for the sub-pixel part. Three changes from the plan, each found by
  the synthetic tests: a parabola alone locked moves to whole pixels (0.25-0.4 px
  RMS at fractional shifts; Lucas-Kanade steps brought it to ~0.06-0.13);
  refreshing templates every frame let a still scene's features wander (σ 0.2 px
  over 1000 frames, 74 % kept; keeping a template while it matches: σ 0.06, 85 %);
  and without the gyro's hint, features moving 6 px a frame or found again after a
  miss were looked for in the wrong place (the window now sits on each feature's
  own last move, ±8 px). A best place on the edge of the search window counts as
  not found (near the image's edge it was often the wrong one). Not met: two of
  the plan's limits (TODO.md, small). 0.2 ms a frame on the Mac.
- **The viewer** (`/`): the map at any snapshot (window over tiles, the old dimmed),
  path, ToF points, the camera picture with features, the ToF grid, colour, pose,
  console, Idle / Manual / Stop, click to go. Checked in headless Chrome against a
  fake robot (`npm run fakerobot`) streaming the replayed drive: a click in manual
  sent `goal -4 -78` and the fake robot drove there; in idle the goal was refused.
- **Found on the way:** the server dropped the space key (it took only `!`-`~`), so
  the console page's Stop button and space key never reached the robot over WiFi.
  Fixed.
- RAM free 194 → 103 KB (snapshot buffer 38, vision ~30, whole-house map 20); stack
  6.5 KB of 8.

## 12 Oct 2026: decided: snapshots over TCP, a viewer that steers, a moving map

Daniel wants to see what the robot does before building the modes, so the order is
now snapshots, mode switching (idle and manual), the moving map with the 4-bit
whole-house map, drive to a point, then camera features (V1). After each action
the robot sends a ~30 KB snapshot over TCP (pose, camera frame and features, one
VL53 frame, the colour reading, the 6 × 6 m window with its anchor and the changed
column tiles); the full UDP telemetry stays as a switch, off at power-up. The
window moves by 2 × 2 m tiles and is the truth over the columns wherever it knows
something; unknown keeps the old column. One PC page shows the map, any past
snapshot and steers by a click on the map (manual mode, live view only; the robot
computes the turn and distance itself). Manual steering became mode 7. Details in
TODO.md.

## 11 Oct 2026: docs cleaned up; the VOTES map removed

The plans had drifted from the code (status lines saying "nothing implemented",
step orders overtaken by the rework), so Daniel asked for a fresh start: every
plan, the old README companions (ROBOT_PLAN, REDFLAGS, REFACTORING, ROBOT_WIFI) and
the camera stripes notes went to `doc/archive/` unchanged; `doc/ARCHITECTURE.md`
now describes the robot as built (written from the code, with Daniel's decisions),
`doc/TODO.md` what is left (big features and ideas apart from small fixes), the
README how we work. The two changelogs (before and during the rework) are this one
file. Before that the map's VOTES variant was removed (READINGS has been the
robot's map since 10 Oct): one map in the replay tool and the viewer, the floor
margin still settable for replay.

## 11 Oct 2026: robot test of `f` with the map: a drive around the room

Boot 54564d43, recording on, real furniture (no cup or box): a scan, then 34 turns
and moves around the room, a scan at the end (36 takes, all stored). Four moves
stopped "obstacle" (moved 8, 22, 30, 17 cm), one didn't start ("closer than 15
cm"), the rest went 50 cm; nothing was touched. Daniel: the stops were 15-25 cm
before the obstacles, looked good. He felt the robot "stop and then accelerate"
sometimes: the drive commands show it in takes 16 (10 → 3 → 10 → 3 cm/s) and 27
(3 → 10 → 3). Replaying the drive through the map: a cell one in front of the
furniture was an overhang, seen from afar (in take 27 with full confidence), and
closer readings erased it, so the room left grew 5-8 cm and the speed, set by the
room left alone, rose. Suggested: no speed-up after braking unless the room grows
more than 20 cm. Daniel: the braking is fine, keep it. Datagrams lost: 0-19 % per
take (the worst on moves 19, 20).

## 11 Oct 2026: `f` stops before obstacles on the map; the whole drive in the viewer

Daniel accepted the suggestions for M4 step 1 (REWORK_PLAN "Next" 3) and asked
whether the stop uses the map the robot keeps: it does, a query on `cell_map`
(`cell_map_obstacle_along()`), no second map. Built in `behaviour.c`: the room left
is checked every loop while moving, the stop point slows the robot like the end of
a move; within 15 cm it doesn't start; back, a note that the VL53 can't see there;
the take ends "obstacle" (TAKE_END reason 7, the PC knows it). Host test: the plain
moves in `test_behaviour` drove into the low box, now found by the map, and stopped
(correct): they now go 30 cm towards the side wall; a 20 cm box put down after the
scan stops `f` 20 cm before its face (15 cm before its cell), `f` again doesn't
start, back stops 25 cm from the wall (its hits fall in the cell before it). The
watch test then failed (3.4° past the 25°/s walker, limit 3°): the moves shift the
random numbers; seeds 4 and 12 fail on the old code too, so it is re-seeded before
watching and the margin noted as open. No recorded drive exists yet; on the five
recorded scans `f` aimed at the cup finds the cup first (41-45 cm from the centre),
now part of `test_map_replay`; low-confidence cells changed no stop there.
Daniel wants to drive around the room and see the map in 3D: the viewer showed one
take at a time, each replayed from an empty map, so it gained the **whole drive**
(`<boot>-all`): every take of a power-up on one timeline (each take's times moved
by the robot's clock, across its wrap), replayed into one map. Checked on boot
0558a0ee (3 takes, 107 s, 1167 frames) in headless Chrome. The 6 × 6 m window
limits the replayed cells too (the same code), not the points. TypeScript 7.0.2
added as a dev dependency (Daniel): `npm run typecheck`; it found the drive view's
lost types and one older Buffer type in `recording.ts`. Then linters (Daniel):
ESLint 10 with typescript-eslint, which supports TypeScript only below 6.1, so
TypeScript went back to 6.0.3 (7.0 is the new native compiler); and cppcheck 2.22
(Homebrew) for the C. `tools/lint.sh` runs all three. First findings, fixed: four
printf `%u` given an int, two test buffers cppcheck saw as uninitialised (one a
false positive), an unused value and a ternary as a statement in the server;
the host tests' 40 asserts on calls are allowed.

## 10 Oct 2026: end of the day; `f` will stop before obstacles

Daniel: `f` keeps moving 50 cm, but stops 15 cm before an obstacle on the map (M4
step 1; recorded in COMMANDS_PLAN and REWORK_PLAN "Next" with the points to settle
before coding; not coded). T6 dropped: done by the day's analysis. The telemetry
plan is done; next is M4. The handover for the next session: REWORK_PLAN "Next".

## 10 Oct 2026: the recorded scans as a regression test

`test_map_replay`: the five scans of 10 Oct (frames in `picoA/app/test/data/`)
through the map; READINGS must find the cup, box, chair base and cupboard in each
(where Daniel put them) and block nothing within 30 cm. Passes; VOTES misses the
cup in 2, the box in 3, the chair in 2. Cost on the Mac: READINGS 1.1-1.6× VOTES
per frame on average, the worst frame the same. On the robot (a scan, recording on):
the longest loop iteration 29.2 ms (`surroundings` 27.3 ms; VOTES ~22 ms), mean 57
µs: fits (frames every 66 ms, DRIVE every 50 ms). The link's "21 lost" didn't
change during the scan (likely at power-up, while the ToF firmware loads).
Daniel: `f` keeps meaning "move 50 cm" (what it does with something blocked ahead
is for M4); driving already feeds the map (every frame, placed by odometry).

## 10 Oct 2026: T4 and T5, the viewer and replay

Built: `/viewer` (three.js 0.186.1 from npm, served locally; first from a CDN
at an old version, changed on Daniel's word; DuckDB 1.5.6-r.1 and ws 8.22.0 to
their newest too): a take's targets in the room coloured by row,
signal, status, height or target, filters, click a point for its data; the
robot's path; a time slider with the robot and its rays; the take replayed in
both map variants as cubes (or their difference); truth boxes per boot and each
variant's score (found, cells not explained). Server: `viewer_api.ts`,
`replay.ts` (builds `tools/replay_map.c` with `cc` when the map code changes; the
tool gained `--json`); `takes.geometry` and `truth.truth_id` added (an import
again fills the geometry). Tests: scoring, truth boxes, a take's view and both
maps replayed from the firmware's sample take. Checked in headless Chrome: the
last scan with the cup, box, chair and cupboard; a test truth box on the cup
scored "found" by both variants (removed again).

## 10 Oct 2026: the robot runs the READINGS map

Robot test (take `0b9377b7-1`, a scan, then `m`): the cup (front-right, row 5),
the box, the chair base and the cupboard on the map. Replayed on the PC, the take
gives the robot's printed map: blocked cells the same 441 of 441 within 1 m (the
whole 4 × 4 m 1555 of 1560: the robot also mapped frames before the take; its
printout was centred one cell over, the robot ending a hair right of 0). Daniel:
the `?` beyond ~1 m (waxed-floor reflections) are fine, the floor isn't sure there.

## 10 Oct 2026: the cup in replay; the READINGS map variant

Replay of the four scans through `cell_map.c` (tools/replay.sh): the cup's L1
cell loses to rays of rows 3-4 passing over it, and a third of row 5's rays end
in G; it is on the map in scans 3-4 (one cell), not in 1-2. Daniel's rules,
built as a second variant (MAP_DESIGN §9): a reading judged as a whole by where
its cone meets the floor (closer: an obstacle, all of it in L1 or above;
straddling: unsure), and a ray only clearing what it would have hit. Tried and
changed while building: hits weighted by the ray's full length (walls 20 %
weaker: now as VOTES); unsure readings giving nothing (floor seen in 60 cells
instead of 129: now their floor-height rays mark floor); passes compared with the
lowest hit (a moved chair leg stayed 30 frames: now the highest). Result: the cup
in all four scans, the 7 cm test box blocked, no false obstacles in the simulated
rooms; the cupboard still missing; cells right of the robot to check with
Daniel. The robot still runs VOTES.

## 10 Oct 2026: T3, the recordings in DuckDB

Built: `store.ts` (the schema of TELEMETRY_PLAN §3; a take imported as it ends,
or again: rows replaced, note and truth kept; each target placed in the world as
`rangefinder.c` / `cell_map.c` do, with the pose interpolated between odometry
reports), `import.ts` (`npm run import`: every take of every raw file again),
the take list page (`/takes`, notes editable), `@duckdb/node-api` 1.5.5-r.5.
Decided while building: the raw per-boot files stay the truth; no per-take copies
in day / boot folders as first planned. All twelve takes of 10 Oct (three TCP
runs and the UDP run) imported in 1.4 s: ~650 k targets.

Found (rows 1-8, top to bottom): the floor rows land where they should (rows 7-8:
z −0.5…−0.3 cm). Row 5 gives no valid return from bare floor under 1 m: all of
them were the box (30 cm), the cup (40-48 cm, row 5 only, in all four scans) or
the cupboard behind; the cup's signal is no stronger than other returns at that
distance. (First read as "row 5 sees the floor at +4.7 cm": wrong, those were the
cupboard.) Rows and columns are numbered 1-8 everywhere now (README
"Conventions"): the console's zone lines, the database, the plans (TOF_MOTION,
SURROUNDINGS, ARCHITECTURE, cross_plan counted from 0 until now; their numbers
moved up by one).

## 10 Oct 2026: T2 over UDP on the robot: done

`2026-10-10-18-08-07-boot-0558a0ee.rec`: no stalls. `5`: nothing lost. Scan: 214
whole frames, 7 half, 5 missing of 226, 3.0 % of datagrams lost. Watch: 877
whole, 28 half, 7 missing of 912, 2.3 % lost, 9 refused on the robot. Losses
mostly single datagrams (31 of 39 runs, at most 6 in a row); odometry gaps 9 in
all, 80-221 ms. 24-28 KB/s (was 30-36). The losses depend on the heading (this run
4-9 % between 0 and 135°, none facing 315-360°): the antenna over the batteries.

## 10 Oct 2026: T2 third run: why it stalls; UDP and a compact format

The third run (`2026-10-10-17-42-34.324.rec`, with `WIFI` records): stalls of 4 s
in the scan and 3 s while watching. The signal follows the heading: −56 dBm
facing one way, −63…−68 over about half a turn (the batteries sit 1-2 cm under
the Pico's antenna); in each stall TCP's window collapsed (25 → 1.5 KB) and it
waited 1.5-3 s for retries; nothing was ever refused on the robot, and the
console's text and heartbeats kept arriving during every stall. So: a few lost
packets, and TCP holding everything behind them.

Daniel: send less, and use UDP. Done: record version 3. The sensor's ambient,
SPADs and signal as u16 (measured ranges far below; capped at 65535), a frame
~1.45 KB instead of ~2; each frame as two halves of 32 zones; datagrams of at
most 1400 B with a number, small records within 50 ms, each ODOM repeated in the
next datagram, the take's first datagram sent twice and its last three times; no
retransmission. The TCP recording connection and its 48 KB buffer are gone
(RAM: recording costs 4 KB, ~132 KB free; lwIP back to 32 KB). The PC listens
on UDP 4212, saves every datagram with its arrival time in a file per boot, keeps
one of each repeat, counts lost datagrams and half / missing frames per take, and
still reads the TCP files. Tests: `test_recorder` (datagrams, halves, caps,
repeats, refusals, the 50 ms flush), `test_wifi_console` (datagrams to the
announced port), Node (both formats, the firmware's own datagrams, the UDP
server).

## 10 Oct 2026: T2 recheck: longer WiFi stalls; measuring them

The recheck (`2026-10-10-17-32-19.506.rec`): odometry complete outside the stalls
(249 of 250 in 5 s), but the connection stalled completely three times in the scan
(6 s worst; 123 frames and 252 other records left out) and once while watching (3
s, 44 frames): even ODOM is lost once the 48 KB buffer is full. The first run had
one 0.9 s stall. The headings during the stalls show no single bad direction. Two
causes fit: the WiFi link (signal, interference; TCP waits 0.5, 1, 1.5 s... after
each loss) or the WiFi chip refusing packets at this rate. Added to tell them
apart: a `WIFI` record every 0.5 s during a take (RSSI; what waits and what TCP
holds, retries, timeout, windows, refusals, for both connections; record version
2), and on the PC `<file>.arrivals.csv` with when each piece of both connections
arrived.

## 10 Oct 2026: T2 robot test, and two fixes

The first recording (`pc/robot/recordings/raw/2026-10-10-17-21-17.795.rec`): `5`
(5.0 s, 76 frames), a scan (15.0 s, 214 frames, 13 left out in one 0.9 s WiFi
stall), a minute of watching (60.3 s, 913 frames, none left out). 30-36 KB/s, ~2
KB a frame (most zones report 2+ targets), no CRC errors, nothing cut; the robot's
counts and the decoder's agree; odometry kept flowing through the stall, as meant.

Found: 5 % of the odometry reports missing (always one at a time): only the latest
report per loop iteration was taken, and iterations take 10-20 ms, sometimes over
20 (drive commands go every ~65 ms instead of 50 for the same reason; harmless
against PicoB's 250 ms). Fixed: `body` keeps the last 16 reports numbered, `pose`
and `recorder` take every new one (tests in `test_body`, `test_recorder`). The
send ring 16 → 48 KB (~1.5 s of stall); RAM ~60 KB free.

## 10 Oct 2026: T2, recording on the robot (TELEMETRY_PLAN)

Daniel's answers: a decoder on the PC in T2; `5` as COMMANDS_PLAN has it; leave
out ToF frames when the WiFi is behind (a 4 KB reserve), no separate WiFi speed
test: the robot test measures it; the latest ODOM right after the take starts; the
32-bit clock stays (runs are shorter than its 71.6 min wrap); `GEOMETRY` doesn't
send each ray's direction (the PC computes it; send as little as possible); a
connection lost during a take cuts it, one that comes up during a take doesn't
record the rest; commits carry no AI co-author trailer (written into the plan).

Built: `recorder.c` (takes, the seven record types of TELEMETRY_PLAN §2.1, CRC-32,
the drop rule, the console's lines taken from stdout as marks, `R`, status in
`p`); `behaviour` starts and ends a take with each action and says how it ended,
and has the record-5-s action (motors off, without PicoB too); `wifi_console`
keeps a second TCP connection for recordings (the two connections share one
`conn_t` code path) with a 16 KB ring, its port from the announcement
(`ROBOCAR-SERVER 4211 4212`); `rangefinder` numbers its frames and gives the raw
results and the zone order; `body` gives the drive commands sent. lwIP memory 32 →
56 KB, TCP segments 32 → 64. On the PC, `recording.ts` (listener on 4212, raw bytes
saved per connection in `pc/robot/recordings/raw/`, decoder, a note per take with
frames, gaps and KB/s) and `decode.ts` (`npm run decode`). Host tests: new
`test_recorder` (every record decoded and CRC-checked; frames left out while
odometry still goes; a cut take; R off), `test_wifi_console` (the recording
connection), `test_behaviour` (a take per action with its end reason; record 5 s);
Node tests decode the firmware's own bytes (`build/test_recorder.rec`). RAM +44
KB (~92 KB free).

Found: a ToF frame is smaller than the plan's 3.1 KB: only the targets found are
sent, ~1.2 KB with one per zone (0.6 KB with none).

## 10 Oct 2026: T1, the commands (COMMANDS_PLAN)

Daniel's answers: stop on space; one turn key (`t`, right in back direction);
motors off as much as possible; `C` clears the map; watching lasts a minute; when
the WiFi can't keep up, ToF frames are dropped and the data must say so; USB and
WiFi behave the same.

Built: the robot is idle with the motors off at start-up and connects to WiFi with
or without USB (no start-up scan, no scan after WiFi). `behaviour` has four actions
(scan 390° only, move, turn, watch 1 min), each switching the motors on at its
start and off at its end, printing "done" with what odometry measured or "stopped"
and why; a new action replaces the running one. The console: space stop, `s`, `f`,
`t`, `r` (direction), `a`, `C`, `p` (with link counters and the direction), `W`; gone:
`g`, `n`, `l`, `q`, `d`, `b`, `w`, the last test result and the 15 s status line.
`robot_test` and its test are removed (moves + telemetry replace them), and with
them `pose_set_origin()` (the map's frame is odometry's from power-up); the most
open direction is gone. The page's buttons follow the keys. Host tests:
`test_behaviour` checks idle, scan, turn ±30°, move ±50 cm, stop, replacing,
clearing and the 1-minute watch.

Found: the behaviour test's 8 cm box at 40 cm was found with 3 of 6 random seeds;
the old test passed by luck of its seed. It is the cup problem (MAP_DESIGN §8.1),
so the test reports it as KNOWN instead of asserting it.

Robot test (Daniel): every key as expected. Scan 14.9 s, +390.8°; moves +50.2-50.3
cm, 0.0-0.1° off; turns +30.5-31.1° (back direction −30.5°); keys pressed while an
action runs replace it (the new one counts from where the robot is then).

Then `v` removed (Daniel): the movement lines are printed only while watching;
idle, nothing is printed (the camera's lines came while idle). Telemetry will record
them as `MARK`s during a take.

## 10 Oct 2026: the cup and the box; plans for commands and telemetry

Daniel's runs: a glossy 6.5 cm cup ~45 cm ahead, a bit left, was on the map once
(one cell, 40 cm ahead, 20 cm **right**); a second scan with the cup and the 7 cm box
to the right showed no cup, and the only new obstacle was 50 cm to the **left**,
beside the robot. The room itself was right in both (not a mirror: the zone order,
the yaw sign, pose timing and the print all check out). The placements are not
explained. Between the runs the robot was turned back by hand (yaw 464.6° → 358.9°),
so both maps share one "up".

Simulation (scratch, not committed), the cup's 3-13 cm cell over a 390° scan: the
cup loses the vote in every frame at 25-60 cm (hits 13-23 % of the passes); ~80 %
of the passes go over the cup inside the layer (rows 3-4 from 1, at 7-13 cm).
Making hits count 4× kept the cup but brought back the ring of false obstacles at
~0.7-0.8 m (as on 9 Oct). Beyond ~71 cm the 5th row sees floor and cup in one zone;
what the real VL53 reads there is unknown (the simulation's nearest-surface model
says floor).

Daniel: the fixes argued from the simulation are weak; get the real data to the PC.
New plans: COMMANDS_PLAN.md (idle at start, one key one operation, scan = 390°
only, move / turn / direction, no test-only actions, no 15 s status) and
TELEMETRY_PLAN.md (raw ToF with all targets + pose per action as a take, `.rec`
files and DuckDB, a three.js viewer, replay). Replaces R0 / M-S and the start-up
scan after a watchdog reset. No code changed.

## 9 Oct 2026 (evening): robot test of smooth following, the old map gone

Daniel's run (scan, `m`, then `a` with `v`, walking across both ways, stopping):
**no more jitter**: following was smooth and stopped facing him. The scan printed no
map; `m` printed the new one. A 6 cm box ~40 cm in front was **not on the map** after
the scan, and later seemed to disturb the tracking when he walked behind it (the
VL53 can't see someone behind something nearer: movement is only "nearer than the
background"). No fixes asked for: written down as open points in the plans.

The one-zone diagnostic answered the earlier question: the one-zone blobs at the
start of each walk were real (e.g. row 4 col 7 read 1.40 m against a 3.27 m
background: Daniel at the edge of the view); a few read against a background of 0
(directions never seen) or just under the margin.

**Tried and dropped on 9 Oct** (kept here so they aren't tried again blindly):
- *A2 started, rolled back* (Daniel: no visible progress): the ToF frame time from
  the INT pin. The current timing error (~5 ms) is 0.3° at 1 rad/s, inside the 1°
  slack of the heading background.
- *A 75-minute soak for the 32-bit clock wrap*: replaced by starting both Picos'
  clocks 30 s before the wrap.
- *Map, after the first robot run (obstacles on the right shown too far)*: (1) an L1
  cell passed only by rays through its bottom 2 cm, (2) the verdict "more than half
  of max(rays, 9)" with closeness per cell. Both made a ring of false obstacles at
  ~0.7 m (the 5th row's rays grazing the floor end 3-6 cm up) and lost far walls;
  reverted. The obstacles turned out to be a chair on wheels (thin parts, gaps).
- *Tracker: a target lost while moving fast toward the edge counts as leaving*
  (predicted direction): Daniel didn't want the robot to try to get ahead of the
  movement. Replaced by following the biggest movement.
- *Following, first version*: turn toward the biggest blob, 5° dead band, minimum
  speed 8.6°/s: stop-and-go every 0.2-0.5 s on the robot. Replaced by the follow
  controller (world directions, fitted speed, 8°/3° start/stop, no overshoot).

## 9 Oct 2026: following movement smoothly; the old map removed

Robot test of watching while turning and the new map (Daniel): detection while
turning works; the new map looks better than the old one. Turning towards the
biggest movement replaced the tracker's leave-and-jump (Daniel: don't predict, start
earlier, turn slowly); then, from the next run's stop-and-go every 0.2-0.5 s: the
direction is kept in world terms (corrects for the robot's own turn since the
frame), the movement's angular speed is fitted over 0.5 s and used as feed-forward,
start at 8° / stop at 3°, no minimum speed, the speed dropped once past where it was
last seen (no overshoot). Host test: a steady walker gets 1 start, 0.5-4.8° lag, at
most 2.9° overshoot when they stop. One-zone blobs at the edges still turn the robot
(Daniel: an animal inspects edge movement); the log now prints the zone's reading
and background to find out what they are. An unsure ToF reading no longer resets a
zone's "steady for 1 s". The old map (`world_map`, floor learning, the scan's kept
frames, the auto print, the motors-off pause after the scan) is removed: `m` prints
the new map, the most open direction comes from it. RAM free 219 KB (was 74).

## 9 Oct 2026: watching while turning, the new map

Reordered with Daniel: visible progress first, groundwork only when a feature needs
it (A2's ToF INT timing was started and rolled back: 5 ms of timing error is 0.3°
at 1 rad/s, inside the 1° slack).

**Watching while turning** (T-R, TOF_MOTION_PLAN §7): `tof_motion` keeps the
background per world direction (8 rows × 256 bins of 1.4°), fed every frame with
the turn from `pose_at` at both ends of the frame. No learning after a stop;
`find_passing()` is gone; floor rows tell nothing while turning; the bins are
forgotten after 10 cm of driving. Host tests: the still-room cases as before;
turning 5 times each way at 0.5/1/1.5 rad/s past a door edge and with the heading
3° off: no movement; someone found in the frame they enter the view while turning,
and in the 2nd still frame after a stop (was ~1.5 s).

**The new map** (`cell_map.c`, design in doc/MAP_DESIGN.md, Daniel's): 9 rays per
zone as long as the reading, passes for free, the end cell for occupied, each ray
weighted by closeness (sigmoid at 1.5 m) and VL53 status; per frame one verdict and
confidence per cell; a cell keeps its best measurement and changes for a better one
or 3 good-enough ones in a row. No floor learning, no floor assumed. Runs beside the
old map (`m` old, `M` new). Host tests: no false obstacles in an empty room or a
hallway, a box blocked, a table top an overhang, nothing beyond stairs down
drivable, a chair leg erased from 1 m, a box kept while standing 10 min 2 m away,
a walker gone after 1 frame. Found: the ground layer may only be "passed" by a ray
going through its bottom (crossing the air above the floor says nothing about it);
standing still the floor is seen in rings at each row's distance; known cases:
under a table top at 15-20 cm ~0.8 m away, 6 false blocked columns (the 4th row's
rays stop at the underside); a small hole beside floor can get a few floor hits.
RAM free 74 KB.

## 9 Oct 2026: rework step A1 (helpers, clock wrap, loop timer)

Shared helpers in `common/`: `stamp.h` (time differences), `geom.h` (`bearing_rad`,
`wrap_pi`), `stats.h` (`nth_value`, `median_value`, `sort_values`), with
`test_helpers`. They replace five `atan2f` bearings, four hand-written time
differences, `pose`'s `after()`, `behaviour`'s `wrap_angle()` and three
`compare_*` + `qsort` copies. `change_grid_observations()` /
`change_grid_biggest()` turn blobs into observations once, for both the VL53 and
the camera detector. Every host test's output was the same before and after.
The fake clock now starts 30 s before `time_us_32()` wraps (the short tests start
nearer), and every test crosses the wrap (checked by printing each test's end
time): no wrap bug found, only test artifacts (a hard-coded frame time, PicoB's
simulated report on multiples of 20 ms of the absolute time). New `loop_stats`:
`p` prints "Loop: N per s, mean, max (slowest: stage)" over the last 10 s and the
free RAM (136 KB). No robot test of its own (Daniel: no regression runs of code
that later steps replace): the first `p` check rides with A2's robot test. No 75
min soak for the wrap: both Picos now start their clock 30 s before
`time_us_32()` wraps (`common/clock_start.h`), so every run crosses it 30 s after
power-up; the movement log still prints seconds since power-up. Rule added to REWORK_PLAN: robot
tests only when a step changes what the robot does or needs the robot's numbers.

## 9 Oct 2026: rework step A0 (Measure) done by analysis

Daniel questioned A0's robot session: RAM and stack follow from the data
structures, and the old loop's stalls go away in A3 anyway. So A0 was done from the
build instead. RAM: everything is static, no `malloc` is linked, 385 of 512 KB
used. Stack: `tools/stack_depth.py` (new) sums GCC's per-function stack sizes along
the call graph, with the calls through function pointers added by hand (printf's
output, lwIP). Core 0 needs ~6 KB at worst: the main loop alone 4.2 KB, 3.2 KB of
it in `observations()` (`tof_motion.c`). That is over the SDK's nominal 2 KB, which
nothing enforces: the stack grows into the two empty scratch banks (8 KB). It works
now, but core 1's stack sits there, so V3 must set both stacks before starting core
1 (already planned). The loop timer and "RAM free" in `p` moved to A1.
ARCHITECTURE_PLAN §1.3 and §8, cross_plan and REWORK_PLAN updated.

## 8 Oct 2026: rework plans (architecture, movement, map)

No code changed. From Daniel's brain dump and an inspiration doc
(`doc/RobotMotionTrackingAlgorithms.md`), four plans were written, reviewed
together by a reviewer and revised: the architecture (today's functions as a
spec, deep modules, red flags), VL53 movement (per-reading confidence, edge times
across neighbouring zones, watching while turning with a heading background),
the map (ground as an ordinary cell layer, the cone-slice rule, confidence-weighted
log-odds, no floor learning) and the camera (features tracked frame to frame into
a record of measurements only; movement detection is one reader and removes the
robot's own turn itself). Decided with Daniel: ground band −7…+3 cm; drivable =
ground + both layers above free; camera dark rather than noisy (≤ 10 ms, gain
≤ 8); no camera images to the PC; recordings not in git; scan after a watchdog
reset. Start: [doc/REWORK_PLAN.md](doc/REWORK_PLAN.md) (order of 21 steps), terms
in [doc/GLOSSARY.md](doc/GLOSSARY.md). It replaces the "fix the misses" next step
of 7 Oct (`find_passing()` goes in T-R).

## 7 Oct 2026: M3b first iteration: turning after a target leaving the view

Agreed with Daniel: as simple as possible for the first iteration. When the target
is about to leave the view (two or more readings, at the edge), turn to where it
will be (estimated from its angular speed and the known turn rate), stop and learn;
if it is seen leaving while learning, continue at the same angular speed. No
smooth following, no turning to a target that stopped, no back to open space or
obstacle check yet. ROBOT_PLAN.md §6.6 has the sentences.

New: the tracker's "leaving" report (`TRACK_LEAVING_*`); `tof_motion` notices
something passing out through an outer column while it learns; `motion_sense`
hands both to the behaviour; `behaviour.c` watches after the scan (or `a`), motors
on, and turns at 1 rad/s (at most 90°). Host tests for all three. Found in the
behaviour test: a fast target's predicted angle beyond 180° was wrapped and the
robot turned the wrong way; now only clamped. The web page (`pc/robot/`) got
buttons for `a`, `v`, `o`, `k` and `c` (M3a's keys were missing).

**On the robot (living room, without USB, the console over WiFi; Daniel walking
around it for ~4 min):** it kind of worked. 11 turns after a target leaving, both
ways, at 10-20 deg/s (+44, −31, −31, −36, −27, −39, +32, −32, +38 deg), turns
ending within ~1° of the command (e.g. +44 asked, +43.8 by the gyro); twice it
turned on after the target left while it learned (−61, −52 deg). Missed: sometimes
it didn't notice the movement at all, and often it didn't notice the target leaving
while it learned. Agreed: good enough for the first iteration. Likely causes, to
look at next: the view is learned only once PicoB reports the robot still (~0.5 s
after stopping), so a target that left before that is never seen; a zone needs 3
sure readings to have a "farthest", so farther than the VL53 reaches (upper rows)
it tells nothing; 2 zones in one frame of the outer column.

## 6 Oct 2026 (evening): M3a: the camera's movement detection

Proposed to Daniel in seven sentences (ROBOT_PLAN.md §6.3) and agreed; key `k`
for the camera's blocks (`v` and `o` were taken: `v` now logs both sensors).
New: `camera_motion` (blocks, background and noise learned over 1 s with the
exposure held, the light taken off as the median change, > 40 % differing = the
light changed: learned again; moved by `change_grid` as on the VL53; steady 1 s =
stopped), wired into `motion_sense` (the exposure is held while still, follows the
light while moving; "Movement (camera)" lines and "the light changed"), host test
`test_camera_motion.c` (25 and 100 frames/s, 11 seeds).

Found in the host test: a small hand sweeping ~66°/s is in each block for only one
used frame and is never found by "2 of 4 frames"; kept the agreed rule (a hand
waving at ~33°/s is found the whole time) and noted the limit in the plan.

**On the robot (walking right to left and back, a hand, a second light on and
off):** both walks and the hand were found on the correct side and moved the right
way (e.g. +22° → −14° for the hand left to right). Three things: every movement
line was followed by "ended": frames skipped to keep ~15 a second returned 0
("nothing moved"); they now return −1 and are ignored (the host test checks it).
Walking past at ~0.5 m, the person filled > 40 % of the view and was taken for a
change of light (twice). A lamp lighting ~25 % of the view was movement for as
long as it was on (~2.5 s: switched off without waiting), though steady blocks
should be taken in after ~1.3 s.

Fixes: the light changed only when more than 40 % of the blocks *start* to differ
in the same frame (a person comes in over several). The host test of someone
walking up until they fill the view then found a second trap: once they cover half
the view, the median change is theirs, so every other block "starts" at once; the
light is now taken only from the blocks that looked like their background in the
last frame. Tried and reverted: "steady" measured from frame to frame, for a bulb
warming up: in the host test a lamp brightening over 5 s still kept moving
(taken-in blocks drift off again); waiting for the `k` prints instead of guessing.
A test-only trap on the way: a `static float light` in the module and in the test
were one variable (tentative definitions in C); renamed `light_shift`.

## 6 Oct 2026 (night): M3a: exposure and movement kept apart

Daniel: the exposure was changed too eagerly; adapt slowly, like an auto-exposure;
a light switched should be movement; and don't mix exposure control with movement
detection: adjust the exposure only when calm, and don't watch with the camera
meanwhile. Now: the driver waits before adjusting (5 s when 25 % off, down to 0.5 s
when far off) and steps exposure × gain by at most ×1.25; frames say when it wants
a change. `camera_motion` holds the exposure while still and lets it change only
after 5 s with nothing moving (or after 30 s of wanting), then learns the view
again. The "40 % start at once = light changed" rule and the median light
correction are gone: a light switched is movement until steady.

Found in the host test: blocks left right at the edge of "differs" after a light
switch flickered in and out of it, and each dip restarted their 1 s steady timer
(movement trickling for seconds, maybe the lamp on the robot); a block that keeps
its new value is now taken in after 1 s even if it dips now and then. The median
light correction kept moving by a few levels while blocks were being taken in,
which also delayed it; slow light is left to each block's drift. Test fixes on the
way: objects drawn with a fixed texture (redrawn noise made them flicker), the
test's clock (0.1 s steps were 80 ms at 25 frames/s), the simulated driver's wait.

## 6 Oct 2026 (last): the tracker fixed, on the robot

Four walks with the fixes: at ~0.5 m right to left and left to right, at ~1.5 m
both ways. Each kept one target from edge to edge (speeds 5-31°/s), no jumps to far
zones, and ended with the correct side ("left the view on the left at +16 deg" … "on
the right at −20 deg"), ~0.5 s after the ToF's movement ended. The tracker does what
§6.6 asks; next is turning to look (M3b).

## 6 Oct 2026 (later still): the tracker on the robot, over WiFi

At ~0.5 m: left to right followed and "left on the right" as it should; right to
left, Daniel was a 24-zone blob centred at +3° plus a 2-zone piece at −17° (his
feet), the tracker matched by centre and stayed on the piece, reported "left on the
right", then jumped to a single zone at 2.76 m. At ~1.3-1.5 m both walks were right
(speeds 13-29°/s, exit sides correct), but at the end of each the target jumped to a
far zone in the same direction (2.80 m, 2.21 m). Fixes: blobs report their leftmost
and rightmost cells; the target is the biggest blob reaching within 10° of where it
is expected, and not more than 0.5 m nearer or farther; target lines are printed
only for frames in which it was seen (one showed an old position). Host test cases
from both logs.

## 6 Oct 2026 (after that): the VL53 tracker

Daniel: implement the tracker now. `tracker.c` (ROBOT_PLAN.md §6.6): one target
among the VL53's blobs, its direction, range and angular speed, lost after 0.5 s
without a blob within 15° of where it is expected: "left the view on the left /
right" from the outer zone columns (beyond ±16°), else "stopped". `motion_sense`
logs it ("Target …" lines with `v`) and forgets it when the robot moves. Found in
the host test: the angular speed from two directions 0.5 s apart was off by up to
~8°/s with ±2° of jitter; now a least-squares line through ~0.8 s. Not yet on the
robot.

## 6 Oct 2026 (end of session): the plan simplified

Proposed next: combining the camera with the VL53 into one target, then turning in
hops, then smooth following. Daniel: too complicated; start with the VL53 alone for
tracking. Written down as ROBOT_PLAN.md §6.6 (tracker in five sentences, then
turning to look in hops); combining (§6.5) and the camera during turns (§6.4) put
off; M3a/M3b in §12 changed to match. Not committed yet.

## 6 Oct 2026 (late night): M3a: the camera on the robot, evening light

Daniel walked right to left and back, walked to the light switch, switched the
light on. The light switch: all 300 blocks moved for ~1.5 s, "ended", then the
exposure was adjusted when calm (40 ms × 10.1, mean 113); two `c` ~10 s apart
within ±1 per block; every block's noise at the 2.0 floor. Most extra camera blobs
were 14-19° below level: Daniel's shadow on the floor (the evening lamp). What
looked like the ToF ending 2-3 s late was a single 5th-row zone at 2.8 m, twice
~15 s apart: most likely his feet on the way to the switch and back. Movement log
lines now start with the robot's time in seconds, to answer such questions from the
log.

## 6 Oct 2026 (later): M3a: the VL53's movement detection

New: `change_grid` (shared by both detectors: scores over 4 frames, thresholds with a
neighbour, absorbing a cell moved for 5 s, blobs), `tof_motion` (each zone's
reference: how often sure / unsure / none, its distances; scores per §6.2),
`motion_sense` (feeds it while PicoB says the robot is still, logs movement), keys
`v` and `o`, and `z` now also prints each zone's signal, ambient light and second
target. `rangefinder` gives the zones' raw readings (`rangefinder_zones()`).

Found in the host test: scoring states with a hand-set weight let rare unsure
frames add up (a 2 % rate of them gave false movement within a minute). Scores are
now bits of surprise (−log₂ of how likely the reading was under the reference),
with a threshold of 20 bits over 4 frames (14 with a neighbour): no false movement
in a minute of a noisy room over 10 random seeds, a person found in 2 frames, an
object put down absorbed after 5.0 s. Which way a target moves moved to the tracker
(it needs the same target in two frames).

**On the robot (step 1, still for ~2.5 min, living room):** ~16 false movements, all
single zones: the same floor-row zone (6th row, left edge) reading 58 cm, its
reflection on the waxed floor, again and again, and far zones (1.7-3.3 m, upper
rows) now and then reading another surface. A reference with one distance per
zone, forgetting in ~3 s, saw each switch as new. Now each zone knows up to 3
readings with how often they come, over ~1 min, learns every reading (one seen
once stays known, and rare), and a zone alone needs 30 bits (3 frames of a new
distance). The host test's room now has those glitches (1-2 frames every ~10 s):
quiet for 5 min over 10 seeds. Each movement line now lists its zones: what they
read against what they are known to read.

**On the robot again (step 1, ~2 min still, then a hand twice):** no false movement;
both hand passes found, on the correct side (+17°, then −18°), at 14-24 cm. The log
showed a new distance scoring 6 bits instead of 10 from its 2nd frame: it had been
learned at once, so a lone zone could reach only 28 of its 30 bits. Readings are now
learned once they leave the 4-frame window (the view takes ~0.8 s to learn); host
test: a thin pole in one zone is found in 3 frames. Zone lines show the bits over
the window.

**Steps 2-4 on the robot, and a rewrite:** walking and a hand were found, but after
a box was put down and taken away, movement went on for a long time. `z` showed why:
almost every zone above the floor rows reports a faint unsure target at ~30 cm
(signal 3-10 against the floor's 150-730), the floor's echo inside the sensor, also
facing just a wall and a door frame; the real target is the next one, sure. Using
the nearest target whatever its status had made the detector watch the echo, and
the bits / known-readings machinery made it hard to see. Daniel: overcomplicated.
Rewritten simply: the nearest sure target per zone, as the map uses; a background
per zone (the middle of its sure readings while learning); movement = clearly
closer than the background (8 cm or 8 %) in 2 of 4 frames; farther is never
movement and becomes the background after 1 s; closer for 5 s becomes the
background. The raw per-zone readings (signal, ambient, second target) are gone from
`rangefinder` and `z`. Two traps the host test found on the way: the farthest
reading as background (one reflection frame while learning became the background)
and "nothing" winning the median for a far target that comes and goes.

**Still, nothing moving (robot facing a wall and a door frame):** steady false
movement, nearly all in the 6th row (−8°): its zones grazing the waxed floor read
the floor (~40 cm) or the wall behind (1.3-2.5 m), and a median background of the
wall made the floor "closer"; also a door frame's edge now and then. Now floor zones
ignore readings beyond their floor patch (the map's limit), the background is the
nearest distance a zone gives regularly (2nd-nearest of 1 s), a zone alone needs 3
of 4 frames, a brief nearer reading that goes back becomes the background, and
farther readings need 10 s in a row. The host room has all of these: quiet over 20
seeds. Detector times are in seconds of `RANGEFINDER_HZ` (Daniel asked about 10 Hz:
to try once 15 Hz works).

**Again (a minute still, a hand, Daniel's wife walking through, a box):** the still
minute was quiet; the hand and the person (small groups of zones at 1.4-2.2 m on
the left) were found; taking the box away gave nothing. But a box put down kept
"moving" for 5 s after it was let go: the 5 s rule called anything new movement.
Movement is change now: a zone closer but steady for 1 s has stopped, and that
distance is its background; `change_grid` lost its absorbing. Host test: a box is
still after 1.1 s, a hand waving for 3 s counts the whole time, 20 seeds.

**On the robot:** box put down: movement while it was handled, "ended" ~1 s after
it was let go; taken away: one line (the hand); the box moved from left to right:
+20°, −3°, −18°, ended. The VL53's movement detection works as intended.

## 6 Oct 2026: M3a started: the camera driver out of bring-up

`picoA/drivers/camera.c`: capture runs continuously into three buffers (one being
filled, the newest complete frame, the one the caller holds), one DMA interrupt
per frame; the PIO program now waits for VSYNC itself, so restarting it late can
only skip a frame, never start halfway. Each frame carries the time of its middle
row's exposure (frame period measured from the frames). `camera_lock_exposure()`
turns auto-exposure off at a whole number of 10 ms with the digital gain making up
the difference. The bring-up firmware uses the driver (same viewer protocol and
modes; 320-wide buffers only there). The app starts the camera at power-up; keys
`c` (frame as blocks, frame rate, exposure) and `e` (lock).

Then reworked from what the robot needs, not from what bring-up had (Daniel): one
readout (160 × 120, Sub4, no binning; the binning experiments, modes 0-4 and the
tone-curve choices removed, and the 320-wide buffers with them); the sensor's
auto-exposure off for good and the driver's own exposure control instead (10 ms
steps, then gain, `camera_hold_exposure()`), so there is no switching between auto
and manual; the frame length follows the exposure and the line period is measured
continuously, nothing assumes a frame rate. The datasheet (V01, found online, kept
next to the repo, README "References") confirms a rolling shutter: frames now give
each row's time. `e` is gone. The bring-up viewer shows the driver's exposure with
a hold checkbox. Builds, host and viewer tests pass; not yet run on the robot
(README, "Camera").

**On the robot (camera steps 1, 2, 5, evening light):** worked first time. Line
period 42.7 µs (measured), exposure 40 ms (the longest step) with gain ×5.9, 24.9
frames/s, mean brightness 98 against the target 100; three presses over ~15 s gave
the same blocks within ±1 (no flicker bands, exposure steady). The middle row's
moment was 24-48 ms before printing (20 ms is half the exposure). Not mirrored: a hand held
at the left edge of the robot's view (from behind the robot) darkened columns 1-8;
the driver then doubled the gain (×5.9 → ×11.6) to bring the mean back to 98, so
the rest of the image got ~1.5 × brighter (why motion detection must hold the
exposure while it has a reference).

## 6 Oct 2026: M3 planned (movement detection and following)

Planning only, no code (ROBOT_PLAN.md §6, §7.1-7.2, §12). Daniel's points: robot
states IDLE / SCAN / WATCH; a common interface for the camera and VL53 detectors;
no assumption that movement goes left or right (react only if the horizontal part
of its direction is > 0.5, else log); follow without stopping between turns, or
someone walking past is gone; use uncertain and flaky VL53 zones, since their
changes are information. Proposed and agreed: a reference per cell (not the
previous frame) in a change grid both detectors share; zone states scored by how
rare they were in the reference; pursuit with the camera reference shifted by the
gyro heading and the map as the ToF reference; M3 split into M3a (still) and M3b
(following by turning). Signal per SPAD, ambient and 2 targets per zone are logged
first and kept only if they help. ST's on-chip motion indicator plugin was
downloaded and checked (identical in ULD 1.2.1, 1.3.0 and 2.0.0) and then not
used: 16 values in 8 × 8 mode, a depth window of ≤ 1.5 m from 40 cm, its own
16-frame reference, useless while turning.

## 5 Oct 2026 (evening): WiFi console (ROBOT_WIFI.md), working on the robot

Daniel wants no USB cable while the robot drives around. PicoA is a Pico 2 W, so
`PICO_BOARD` is now `pico2_w` for every firmware. New: `picoA/app/wifi_console.*`
(joins the WiFi, finds the PC server by its UDP broadcasts, sends the console and
takes keys over TCP, heartbeats both ways, reconnects by itself; a second stdio
output and input next to USB, so `debug_console.c` keeps its `printf`s) with a
host test against a fake WiFi chip and lwIP; `pc/robot/` (Node server and browser
page: status bar, a button per key, the log, a log file per run). Start-up
changed: on USB PicoA does nothing until a key (`n` scans, `w` connects to WiFi);
without USB it tries the WiFi, then scans. The scan no longer starts when a
serial monitor opens. Host tests and the server tests pass.

**On the robot:** worked first time. Powered up without the USB cable, PicoA joined
the WiFi, found the server, did the start-up scan (shown on the page), and took
keys from the page. While setting up, Claude's copy of the template overwrote
Daniel's `wifi_config.h` (Daniel re-entered it); the first rebuild didn't pick up
the new file because the build had never seen it (recompiled; tracked since).

## 5 Oct 2026: M2 passed; the map reworked

**M2 test (latest `picoA_app` of 4 Oct, waxed wood, living room).** The start-up
map matched the room (walls 1.5-2 m away, the table and sofa legs, an object ~40 cm
behind); no `##` on open floor. Using the unlearned 5th row again had turned the
area behind-left from unknown into free out to the walls. Daniel placed objects
to the left, then `n` and `q`: they were mapped where they were, the robot faced
away from them, and after the square (odometry 1.1 / −1.5 cm, 363.0°, as on 4 Oct)
`m` showed walls and objects in place and no obstacles from braking. **M2 passed.**
Red-flag review: REDFLAGS.md, "M2 review pass" (commit `bf30030`).

Found in the M2 test: isolated unknown cells inside the free area (often in radial
lines) cut the free distance short, so the robot turned away from a more open
front-right; map changes counted 1584 after one scan and a square (too noisy for
M5 as they stand). The `**` puzzle (it seemed to point the wrong way) was `n`
having reset the map's up between the scan and the square.

**Gaps.** The floor rays (7 cm up, pointing down) leave the 2-12 cm layer before
they reach the floor, so the last stretch of every floor ray never cleared layer 0.
Fixed: a ray that reaches the floor clears layer 0 all the way to it (anything
standing on the floor 2 cm or taller would have blocked it).

**Nothing fades (Daniel).** Before: R2's 240 s timer (+60 s per sighting, −60 s per
empty reading, counting down in real time), and cells turned unknown after 240 s
unseen. Now: a cell changes only when measured and keeps the time of its last
measurement; an obstacle clears after 6 empty readings in a row. Curiosity about
old cells will be the behaviour's job.

**Drops (`?`).** First version: rows 6-8 marked `?` on no return or a reading 20 %
past their floor, at once. On the robot: a ring of `?` at ~50 cm. Cause: the 6th
row sees floor anywhere from 35 to 71 cm (a 5.6° tall zone on a grazing floor), so
readings of 54-71 cm were floor, not drops. Fixed: "beyond" means past the far end
of the zone's floor patch plus 15 % (test: readings anywhere in the patch, 2157
false drops with the old rule, 0 with the new). The ring stayed thinner: `z` showed
the 6th row sometimes reads the wall (184 cm, a reflection off the waxed floor),
about once in 24 readings. Then: `?` only after 3 such readings with no floor seen
in between, and (Daniel) the 6th row doesn't tell drops at all; only rows 7-8
(steady at 28-31 and 20-22 cm) do. The VL53 status 12/14 zones top right moved to
top left when the robot was turned: the scene (two surfaces in a zone), not the
sensor. Living room afterwards: no ring, 2.0 m free on average, 2 `?` in front of a
white glossy cupboard (reflections; accepted).

**Desk.** A start-up scan 10-15 cm from a desk's edge learned the floor in only 9 of
32 zones (rows 6-7 none): half the turn looked over the edge and the long readings
spoiled the floor; without a floor rows 7-8 can't tell a drop, and the map showed
`.` beyond the edge. Fixed: floor learning takes only readings inside each zone's
floor patch (±2°); rows 7-8 fall back to the floor the sensor's 7 cm height gives;
`.` only where the floor was seen, `:` for free without floor seen. Desk again:
rows 7-8 learned (29 / 21 cm), `?` along the edges ahead and right, `:` beyond, `.`
only on the desk. Floor learning stays (Daniel asked why learn at all): the 6th row
reads 35-53 cm where geometry says 48.

**Removed object.** `n`, object removed, one turn with `r`, `m`: the object cleared,
the rest stayed. `:` showed right next to the robot and between the rings where
the floor rows end. Fixed (Daniel: assume floor in the blind spots): within 15 cm
of the robot is floor with nothing on it, and a floor reading marks its zone's
whole patch. On the robot `.` then also reached 1-1.6 m to the left: nose up ~3°,
the 6th row's patch reached 1.6 m. Fixed: nose up no longer stretches the 6th
row's patch. Last run: solid `.` disc ~50-60 cm around the robot, `:` beyond.

Commits: `bf30030` (M2 passed, review), `727264c` (gaps, no fading, drops, floor
seen), `8b7407f` (blind spots).

## 4 Oct 2026: new motors, M1 finished on waxed wood, M2 written

**Motor change.** All four motors replaced: the old ones were Pololu #2208 (298:1
LP 6V, 12 CPR #3081 encoder boards on the front ones only, encoder signs opposite
to the motor signs); the front-right one sometimes didn't start (it kept stopping
the tests with "right wheels not following"). New: GA46-N20E-0043 with Hall
encoders on all four wheels. The encoder constant was inferred from the first run
(126 rpm with the old 12-count constant = 54 rpm) and confirmed (~55 rpm on all
four wheels at full power, lifted). The left encoders' power was first wired
reversed (LEDs off, boards cool); fine since the fix. Coded: the encoder driver
counts all four in PIO instead of GPIO interrupts, odometry averages front and
rear per side, `drive`'s wheel stop judges each wheel, the bring-up prints every
wheel. All four encoder signs checked. PicoA had still been on protocol v3: both
on v4 since.

**M1 with the new motors (waxed wood).**
- Square: odometry 1.2 cm forward, 1.2 cm right, 362.6°; the real end pose
  practically the same. No safety stops.
- 10 turns: all 10, no stops; gyro 3600.5° in 126 s (28.5 °/s for a 28.6 °/s
  command); wheels −898.3 / +898.7 cm; effective track width 28.6 cm; the robot
  ended ~15° past the mark (gyro 0.42 % low: no correction) and really ~15 cm back,
  5 cm right, which odometry can't see.
- 2 m straight (USB unplugged): odometry 200.2 cm (wheels 199.9 / 200.5 cm),
  heading −0.1°, 0.1 cm sideways; real ~200.5 cm (+0.15 %): `WHEEL_DIAMETER_M`
  stays 9.0 cm. PicoA kept running on the battery; the result was printed on
  reconnecting and with `t`.

**M2 written:** `tof` split (sensor part in `drivers/`, USB streaming in
`bringup/tof_stream.c`); clock sync in `body`; `pose`, `rangefinder`, `world_map`,
`surroundings`, `behaviour`, `motion.h`; console keys `n`, `m`, `z`; host tests incl.
the start-up scan in a simulated room.

- **First run:** the sensor is not mirrored (hand test on `z`). Only the first of up
  to 4 targets per zone was used, so most zones were "unsure"; the floor rows read
  the near edge of their 5.6° floor patch (6th row ~35 cm, not 48), which drew a
  ring of false obstacles at ~60 cm; the row above the floor rows reached the floor
  at its lower edge when the robot nodded (far `''`); the map's up was PicoB's
  power-up heading. Fixed: closest sure target; the 5th row learns the floor too;
  each floor zone learns its effective angle and scatter; readings that may be
  floor at a zone's lower edge are free space; the scan's start is the map's
  origin.
- **Second run:** much better map (floor rows 21 / 29 / 38-43 cm). PicoB stopped
  with "drive commands stopped arriving" after the map print (mapping ~220 frames
  plus printing 3.4 KB kept the loop busy > 250 ms); a false `##` ~35 cm ahead-left
  (maybe the USB cable). Fixed: motors off while the map is built and printed; `m`
  switches them off first; ties in "most open" pick the middle of the widest open
  sector; a floor zone whose learned floor is farther than 1.25 × its centre's
  isn't learned (the 5th row in a room mostly sees walls); `z` shows what each zone
  decided and what each floor zone learned.
- **Third run:** the start-up scan ran without a stop; floor rows 6-8 at ~45 / 30 /
  22 cm, the 5th row rightly not learned; the false obstacle ahead-left gone.
  After it: an unlearned 5th row is used like the rows above.

Commits: `a3c93de` (motors, PIO encoders), `1d81812` (M2).

## 3 Oct 2026: M1 written, first calibration runs, review

Written: the calibration tests as console keys (`robot_test.c`), STATUS with the
gyro bias, wheel distances in ODOM, a 15° tilt stop on PicoB, the status line
every 15 s, no stop on USB unplug, host tests for `body` and `robot_test`.

| Test | Result |
|---|---|
| Tilt stop | Works: lifting one side stopped the square test with "tilted more than 15 deg" |
| Gyro drift, 10 min still | Bias −0.328 °/s, wandering only 0.009 °/s (−0.3328 … −0.3239): at most 0.5° per minute of driving. Yaw frozen while still. No change needed |
| 10 turns | Turn rate held at 28.6 °/s for 7 turns, then "right wheels not following" |
| 2 m straight | Ran, but the result was lost |
| Square (twice) | Odometry 3.6 / −1.9 cm, 363.4° and −0.5 / −3.3 cm, 364.7°; real end pose not measured |

- Front-right motor sticking: the controller reached full power within ~0.6 s and
  the rear-right motor on the same driver turned, so it was the motor, gearbox,
  wiring or driver channel A, not the software. Solved by the motor change.
- Console bugs: the welcome text and last result, printed the moment the USB
  connects, didn't show on the Mac, and later tests overwrote the stored result.
  Fixed: printed ~1 s after connecting, `t` reprints. Unexplained: after `f` and
  `g` (motors in a safety stop) nothing was printed, though the robot drove ~2 m;
  not seen since.
- Review pass (REFACTORING.md, all applied): new `brain` module on PicoB, MOTORS
  request numbers (protocol v4), USB print timeout, test table in `robot_test`,
  shared fakes. Commit `43081ca`.

## 2 Oct 2026: M0 passed

Square test on waxed wood, 50 cm sides at 10 cm/s, turns at 0.5 rad/s:

| | Odometry | Measured | Difference |
|---|---|---|---|
| End position, forward | 1.3 cm | 2.0 cm | 0.7 cm |
| End position, right | 1.1 cm | 1.4 cm | 0.3 cm |
| Total turn | 362.6° | ~362–363° | < 1° |

- Link: 0 bad and 0 lost frames. Speed held at 10.0 cm/s; turns at 26–32 °/s for a
  28.6 °/s command; heading within ±0.2° along each straight leg.
- The ~2.6° extra turn is the square test stopping each turn 0.5–1.8° late, not an
  odometry error.
- Roll dips to −3…−5° during turns in place (the body leans on its tyres).
- Found on the robot and fixed: the IMU breakout is mounted turned 180° (X backward,
  Y right); the app never started the encoders; both encoder signs were reversed.

## Before: PCB bring-up

Every connected part verified with the bring-up firmware and viewer (tag
`pcb-bringup-v1`). Decided while planning M0: taking the camera driver out of
bring-up moved to M3; losing PicoA's serial monitor stopped the robot (dropped in
M1: the 2 m test runs with the USB unplugged).
