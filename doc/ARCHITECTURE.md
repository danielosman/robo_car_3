# RoboCar — architecture (as built)

How the robot works today, module by module, and where the code is. Written from
the code (11 Oct 2026); brought up to date 16 Nov 2026 (the data-flow rework,
[DATA_FLOW_PLAN.md](DATA_FLOW_PLAN.md); the outline maps and the pose correction,
[OUTLINE_MAP_PLAN.md](OUTLINE_MAP_PLAN.md)). Open work is in [TODO.md](TODO.md), history in
[CHANGELOG.md](CHANGELOG.md), words in [GLOSSARY.md](GLOSSARY.md). Old plans and
designs are in [archive/](archive/). How to build and run is in the
[README](../README.md), the robot tests in [ROBOT_TESTS.md](ROBOT_TESTS.md).

**Keep this file current.** When a module changes, change its section here. No
history goes here (that goes in the CHANGELOG), and no plans (they go in TODO.md).

## 1. The whole robot

- **PicoA** (Pico 2 W, the brain): the VL53L8CX ToF sensor, the HM0360 camera,
  the OPT4048 colour sensor, WiFi. It keeps a 6 × 6 m map around itself (to stop
  before obstacles and before floor it hasn't seen), watches for movement, finds and
  follows camera features, runs the commands the server's API sends (one line
  each, answered when it has ended), prints its console on USB and over WiFi, and
  sends a snapshot of what it knows when a command asks.
- **PicoB** (Pico 2, the body): four wheels with encoders and the IMU. It drives at
  the speeds PicoA commands, reports odometry and tilt, sends the IMU's raw
  readings (104 a second), and stops the motors by itself when something is wrong.
- **The PC** (`pc/robot`, Node): the command API with its one queue, which the
  `robot` CLI (an agent's or a person's) and the viewer and steering page both
  use; the page (the PC's map at any snapshot with the path driven, its camera
  picture with features, ToF, colour, pose; the log; steering); DuckDB, the one
  store of what the robot sends: its moves, every ToF frame and imu record of a move,
  its statuses and snapshots; and the PC's own maps, built from the stored frames:
  the whole-house cell map (the robot's C map code in a helper program) and the
  outline maps with their walls, which also give a corrected pose.

The two Picos talk over a UART link (1 Mbaud). PicoA talks to the PC over WiFi: one
TCP connection with framed messages both ways (console lines, status, answers, moves
with their ToF frames and imu batches, snapshots; commands back). The robot's
measurements (ToF frames, imu batches) go only during moves; the rest (console,
status, answers, snapshots, the map window when asked, "map cleared", "corrected")
whenever it happens.

**The robot does nothing by itself.** After power-up it is in manual mode with the
motors off, joins the WiFi and waits for a command. Each command does one thing. A
mode says who chooses the actions: idle (nobody) or manual (the operator, by
commands: from the CLI, or the page's buttons and clicks on its map).

### PicoA's main loop (`picoA/app/main.c`)

One superloop on core 0, no RTOS, nothing allocated at run time. Each iteration
runs, in order: `body` (the link to PicoB), `pose`, the IMU pipeline (PicoB's imu
records, on PicoA's clock, to `move`, which batches them for the PC during a move), the ToF pipeline (a new frame
to the PC during a move, into the snapshot, the map and watch, below), `camera`,
`watch` (watching; it takes the camera's frames), `vision` (camera features, every
3rd frame), `move` (the running move's phases; inside it `behaviour`'s action), the colour sensor
(read when it signals a new reading; its brightness goes to `watch`), `guard`, `snapshot`, `link_pc` (the link to the PC), `commands` (the
server's commands, and their answers). `loop_statistics` times every stage. Core 1 is not used.

### Frames and conventions

- Robot frame: x forward, y left, z up. Angles: + = left, nose up, left side up.
- The map's frame is odometry's from power-up (where PicoB started). It never
  moves: all moves of one power-up share it. The PC may send a correction
  (`correct`, below): from then on the robot's pose and everything it sends are
  corrected by it. It is off by default (`robot config correct`).
- Times are PicoA's `time_us_32()` (µs, wraps every 71.6 min). Both Picos start
  their clock 30 s before the wrap (`common/clock_start.h`), so every run and every
  host test crosses it; `common/stamp.h` takes differences across it.
- VL53 rows and columns are numbered 1-8 where people read them (row 1 at the top,
  column 1 on the left as the robot sees it); array indexes in the code start at 0.

## 2. PicoB (`picoB/app/`, `picoB/drivers/`)

- **`drive`**: closed-loop wheel speed per side, on both encoders of the side
  (averaged; both motors of a side get the same power). The turn rate is trimmed
  with the gyro, so turns are accurate despite skid steering. Commands are limited
  and ramped against wheel slip. Faults: a wheel not following its side's target
  for 1 s, or pitch or roll beyond 15° for 0.3 s (a lift or a fall; a shake is shorter).
- **`odometry`**: the IMU's axes turned into the robot's by the mounting
  (`common/mounting.json`, given to `odometry_init()`); heading from the gyro, distance from the encoders (each side the
  mean of front and rear), tilt from a complementary filter (gyro short-term,
  gravity long-term; gravity only from samples whose length is 0.85-1.15 g, so a
  shake, clipped at the accelerometer's ±2 g, doesn't read as a tilt). Detects standing still; while still the heading is frozen
  and the gyro bias is measured again, so standing costs no drift. **The imu
  records:** each 4 of the IMU's samples (416 a second) averaged into one
  `imu_record_t` (104 a second; `odometry_imu_take()`, the newest 8 kept): acceleration and gyro
  x, y, z as the sensor's own int16 counts (±2 g, ±250 °/s), its own axes, nothing
  taken out (the gyro's bias neither), rounded to the nearest count (halves away from
  zero), stamped with the middle of the times PicoB read its samples (a small steady
  lag after the sensor measured them, plus a loop's jitter) on PicoB's clock. Its 4
  samples are always consecutive: a sample skipped (more than 1.5 sample times since
  the one before) drops the partial record and starts a new one, so the skip shows
  as a gap. Records not taken in time and partial records dropped after a skipped
  sample are counted (`odometry_imu_lost()`, `odometry_imu_skipped()`; `robot picob report`). Training
  data for the PC; odometry itself uses the float samples.
- **`brain`**: PicoA as PicoB sees it. Answers PicoA's greeting, keeps the motors
  off until the protocol versions match, applies CONTROL (a new request switches the
  motors, then the speed is taken), sends ODOMETRY (50 Hz) and each imu record as it
  is made (`MESSAGE_IMU`), runs PicoB's commands (`console`) and ends each with DONE.
  **Safety stops:** no CONTROL for 250 ms, or a fault from `drive`, switch the motors
  off until PicoA asks for them again; each is reported once (a tilt stop with the
  tilt watch).
- **`console`**: PicoB's commands, as text from PicoA (`robot picob <text>`): `report`
  (the gyro bias, imu records lost and skipped, whether the settings are their
  power-up values, the tilt watch since the motors went on), `get`, `set <name>
  <value>`. Answers as log lines. A new command needs only PicoB's firmware.
- **Settings** (`common/setting.h`): odometry's `tilt_tau_s`, `gravity_min_g`,
  `gravity_max_g`; drive's `tilt_max_deg`, `tilt_time_s`. Back to their power-up values
  on every start.
- **The tilt watch** (odometry): since the motors last went on, the samples, those
  outside the gravity band, those clipped (acceleration, gyro), the accelerometer's
  length, the largest pitch and roll. Sent only when asked (`report`) or on a tilt stop.
- **Drivers:** `imu` (ISM330DHCX on SPI0, 416 Hz; `imu_read()` gives the sample in g
  and °/s, the gyro's power-up bias taken out, and the same reading as raw counts), `motor` (two TB6612FNG, 20 kHz
  PWM), `encoder` (quadrature counted by PIO, 8344 counts per wheel turn).

## 3. Shared between the Picos (`common/`)

- **`link`**: UART0 (GP0/GP1), COBS frames with CRC-16, interrupt-buffered, never
  blocks; a damaged message is dropped. The messages are packed structs in
  `link_messages.h`, one header for both Picos (protocol version 8): HELLO (both
  ways); CONTROL (the motor switch, its request number and the speed, repeated every
  50 ms and at once when the motors switch) and COMMAND (one of PicoB's commands, as
  text) (A → B); ODOMETRY (37 B, 50 Hz), IMU (16 B, 104 Hz), LOG (an answer's line or an
  event), DONE (a command ended: ok, its line count) (B → A). Debug data is an answer
  or an event, never a stream ([COMMUNICATION_PLAN.md](COMMUNICATION_PLAN.md)). The
  receive buffer (1 KB) holds ~230 ms of PicoB's traffic; bytes beyond it are lost (a bad
  frame, the rest counted as lost); the send buffer is 2 KB (an answer's lines fit).
  ~4.5 KB/s from PicoB of the ~100 KB/s the UART carries.
- **`setting`**: named numbers a Pico's console reads and sets while it runs (`get`,
  `set <name> <value>`), each module owning its list; checks the name, the range and
  whole numbers, and writes the answer's line. Nothing is stored.
- **Helpers**: `stamp.h` (time differences across the wrap), `geometry.h` (bearings,
  `wrap_pi`), `statistics.h` (n-th value, median, sort), `units.h`, `clock_start.h`, `crc32.h`
  (zlib's CRC-32, for snapshots).
- **The mounting** (`mounting.json`): where the sensors sit, the one place for it.
  The ToF: 3.2 cm ahead of the centre, 2.6 cm right, 9 cm up, zones of 5.625°, its
  zone grid turned 90° on the PCB. The camera: 2.5 cm ahead, 0.5 cm right, 10.8 cm
  up, f 188 px, tilt −2.0° (fitted 12 Dec), 160 × 120. The IMU: its axes turned into the
  robot's (180° about z). CMake reads it at configure time (`mounting.cmake`, again
  when the file changes) and writes `robot_mounting.h` into the build dir:
  `ROBOT_MOUNTING`, a `mounting_t` (`mounting.h`). Only each Pico's `main.c`
  includes it and passes it on: PicoA to `tof_rays_init()`, `tof_init()` (the zone
  grid's turn) and `watch_init()` (the camera), PicoB to `odometry_init()`. No module
  has the numbers. A wrong zone turn makes `tof_init()` fail ("ToF sensor not
  working"), a wrong camera makes the camera not watch (main.c prints both). The
  PC reads the same file (`pc/robot/src/mounting.ts`). Host tests make the header
  with the same script (`build/host/`); the ones on recordings pass the mounting
  from before the PCB was lifted (`picoA/app/test/mounting_before_lift.h`: the ToF
  at 7 cm, the camera at 8.8 cm).

## 4. PicoA (`picoA/app/`, `picoA/drivers/`)

### Sensors and pose

- **`body`**: PicoB as PicoA sees it. Greets it, repeats CONTROL every 50 ms
  (PicoB stops after 250 ms without one; once PicoB has made a safety stop, CONTROL says
  motors off until they are switched on again), passes PicoB's commands on (one at a
  time, waiting 1 s for DONE, counting lines lost), keeps the last 16
  ODOMETRY reports numbered (so a slow loop iteration loses none) and translates
  PicoB's clock into PicoA's (the smallest delay of the ODOMETRY reports). PicoB's imu
  records get their time on PicoA's clock as they arrive and wait to be taken
  (`body_imu_take()`, the newest 32, ~0.3 s; the lost counted); records before the
  clock is known (a hello, then no report yet) are dropped. PicoB's log lines are
  printed as `B: ...`.
- **`pose`**: the odometry reports of the last ~1.3 s, so `pose_at(t)` gives where
  the robot was when a sensor frame was measured (interpolated; pitch included,
  roll not).
- **Drivers:** `vl53` (the ST ULD over SPI0, all four targets per zone; only `tof`
  reads it), `camera`
  (HM0360, 160 × 120 monochrome, subsampled by 4, no binning; its numbers in
  [CAMERA_PARAMS.md](CAMERA_PARAMS.md); captured by PIO and DMA in the background, its
  own exposure control in 10 ms steps against mains flicker, each row's time for
  the rolling shutter; `camera_last_frame()` gives other readers the frame
  `watch` took), `opt4048` (the colour sensor on I2C0: coherent readings of
  its four channels' raw registers, ~2.5 a second, each read when the sensor's INT pin
  pulses (GP3, an interrupt); converted to lux and colour on
  the PC).

### The ToF pipeline (`tof`, `pose_stamp()`, `tof_format`, `tof_rays`)

`main.c` shows it: **poll → stamp → to the PC during a move (`move_tof()`, packed for
the map use) → the snapshot (packed for the snapshot use) → pack and unpack per use →
the map, watch.**
Each name is one piece of data ([DATA_FLOW_PLAN.md](DATA_FLOW_PLAN.md), the names;
the types in `tof_frame.h`).

- **`tof`** (`tof_poll()` → a **tof_frame**): the only reader of the sensor's
  results and status numbers (driver `vl53`). 64 zones, 8 × 8, as the robot sees
  them (it turns the sensor's zone order by the mounting's `zones_turn_deg`, given
  to `tof_init()`). **One target per zone:** the first with status 5, 6 or 9 and a
  distance (the sensor gives the closest first; its echo at ~30 cm often comes
  first with status 12 or 14 and is skipped). Per zone: distance (mm), signal
  (kcps per SPAD), sigma (mm), **kind** (sure: status 5; less sure: 6 or 9;
  unsure: targets but none valid, the first one's numbers; nothing), and how many
  targets the sensor saw. Per frame: its number, its middle time and **its own
  period** (how long it measured): readers take the period from the frame, never
  from a global rate. The rate is a setting (`tof_init(&mounting.tof, hz)`, 1-15;
  `main.c` starts it at 10); the sensor's firmware is uploaded once (~2 s), a new
  rate only restarts it. `status` prints the rate set and the frames a second
  read (over the last 16). Its numbers in [TOF_PARAMS.md](TOF_PARAMS.md).
- **stamp** (`pose_stamp()` in `pose`) → a **posed_frame**: the frame and where
  the robot was at its middle (x, y; yaw wrapped to ±180°; pitch), how far it
  turned during the frame's period, whether PicoB said it stood still, and
  whether there was a pose at all (no PicoB: none).
- **`tof_format`**: packs a posed frame for a **use** (map, watch, snapshot) and
  unpacks it; pure functions. A table says which format each use gets; today one,
  **compact**, for all: a 21 B header (frame number, time, period in 0.1 ms, x and
  y in mm (±32.7 m: plenty for a flat), yaw, pitch and the turn in 0.01°, flags
  still and pose known) and 4 B per zone (distance in whole cm, 0 nothing, 255
  "beyond 2.54 m"; signal and sigma capped at 255; kind and targets): 277 B,
  2.8 KB/s at 10 Hz. **The map and watch read the frame after packing and
  unpacking** for their use: the same data the PC will get (a frame that fails to
  unpack is skipped). An unpacked frame says from which distance on it only knows
  "at least that far" (2.55 m); the map takes such a zone as free up to there
  (weighted by its kind), watch as "free up to it" as any reading.
- **`tof_rays`**: where the zones look, from the mounting (`tof_rays_init()`,
  before anything else: the ToF 9 cm above the floor, 3.2 cm ahead of the centre,
  2.6 cm right). For a posed frame it places a zone's reading in the world (its 9
  rays, their end point and height span) and gives its **verdict**: obstacle,
  floor or unsure (below). Also each zone's direction, the sensor's place and the
  floor rows' limits for watch, and rays with the robot's pitch for the tests'
  simulators. Pure geometry, no sensor: the PC's helper will compile it.
- Only `tof` reads the sensor's results: nothing else sees the driver's structs.

### The map (`cell_map`)

`cell_map_add()` takes every posed frame of the map use (one without a pose is
left out), moves the window with the robot first, and maps each zone where the
robot was when the frame was measured. Nothing is learned first; `clear_map`
clears the map. Unsure zones tell nothing.

- **Cells** are 10 cm cubes in a 6 × 6 m window that follows the robot (below),
  in three layers: **G** (ground, −7…+3 cm), **L1** (3-13 cm: what blocks the
  13 cm robot), **L2** (13-23 cm: overhangs). A cell is unknown, free or occupied,
  with the confidence of the measurement that set it and a doubt counter (1 byte).
- **Rays:** each zone shoots 9 rays (at 1/6, 1/2, 5/6 of its width and height), as
  long as its reading (`tof_rays`). A ray **passes** the cells it crosses and **ends** in one.
  A G cell is passed only by a ray leaving through its bottom (over a hole or a
  drop). A zone with nothing in range passes cells up to 1 m; one "beyond 2.54 m"
  passes them up to 2.55 m and ends nowhere.
- **A reading is judged as a whole** (`tof_rays`' verdict) by where its zone's
  cone first meets the floor (along the ray, the ToF at 9 cm: row 8 ~23 cm, row 7
  ~31, row 6 ~46, row 5 ~92 cm, rows 1-4 never; the centre rays meet it at
  ~27 / 37 / 61 / 183 cm):
  - closer than 0.9 × that: an **obstacle**, a **detection**. Which of the cells its
    9 rays end in holds it isn't known, so all of them are marked occupied (in L1
    or above: rays ending below 3 cm are lifted to L1), each as sure as the whole
    reading, however its rays happen to split between cells;
  - otherwise all rays ending below 3 cm: **floor** (they hit G);
  - otherwise **unsure** (grazing the floor, or a low thing on it): only its rays
    at floor height hit.
- **A ray clears only what it would have hit:** a pass counts against a cell only
  if the ray went through it at or below the highest point hit there + 1 cm. So
  rays passing over a low thing don't erase it. The cell keeps that height while it
  is occupied, or doubted, until a pass below it finds nothing.
- **A detection beats the passes beside it:** a cell marked by a detection gets no
  passes in that frame. A thin leg fills 2 cm of a 10 cm cell, and the other zones'
  rays pass it on their way to the wall behind (snapshot 35, 12 Oct: the legs were
  "drivable, 15/15", and go-to drove into them).
- **Weights:** a reading counts `c(d) × v`: closeness, a sigmoid that is ≈1 up to
  0.5 m, 0.5 at 1.5 m and ≈0 at 3 m; and the VL53's confidence of the target used,
  1 for status 5, 0.5 for 6 or 9. In L1 and L2 a hit's d is the reading's length,
  a pass's d where the ray leaves the cell (it shows the cell free only that far);
  in G both are where the ray enters the cell.
- **One frame's verdict on a cell:** in L1 and L2, H = the strongest hit in it, P =
  the strongest pass (rays are not added up: a thin leg's few rays count as its
  whole reading). Occupied if H > P, else free, with confidence
  q = |H − P| / max(H + P, 1): one sure, close reading gives q = 1. In G the rays
  are added up and q = |H − P| / max(H + P, 9): the floor fills a zone, and the few
  steep rays of a reading that end a little below it (one length for all 9) must
  not outweigh the ones that hit it.
- **A cell keeps its best measurement:** the same verdict raises its confidence;
  a different verdict replaces it at once if more confident, or after 3 frames in a
  row with q ≥ 0.3 (a status-5 reading from within ~1.7 m, a status-9 one within
  ~1.4 m); weaker frames are ignored, so a far, wide footprint can't thicken again
  what was seen from closer.
  Frames are not added up, so standing still doesn't wear away what was seen from
  closer, and a moved chair or a walker clears within a few frames.
- **Around the robot:** G within 15 cm of the centre is floor and L1 free (it
  stands and turns there); L2 within 25 cm, never seen by any zone, is set free if
  still unknown.
- **Columns:** blocked (L1 occupied), overhang (L2 occupied, L1 not), no floor (G
  free: a hole or a drop), drivable (floor seen, L1 and L2 free), open (L1 and L2
  free, G unknown), unknown.
- **Floor first:** `cell_map_clear(x, y)` (at power-up the origin, on `clear_map` the
  robot's pose) centres the window there and seeds floor 35 cm around it (the robot
  stands on floor; row 8 first sees it ~25 cm ahead). Ground-layer passes count only
  within 50 cm (farther, shiny floor reflects).
- **Queries:** `cell_map_column()`, `cell_map_column_of()` (the one column rule: the
  robot's and the PC's), `cell_map_stop_along()` (how far along a path the nearest
  stop starts: an obstacle, blocked, overhang or no floor, in either direction; or,
  driving forward, floor not seen yet within 25 cm, only under the robot's own width,
  and whether the stop is that), `cell_map_print()` (4 × 4 m as text, for the tests).
- **Where a drive stops** is `room` (`room.h`, pure; the PC's helper compiles it, so
  `robot check` asks the same rule): 15 cm before the stop from the front (back)
  edge, on a path the robot's width plus 5 cm each side; with less than 1 cm of room
  it doesn't start. A stop for floor not seen yet says so (`room_unseen_floor()`: the
  robot's line, the move's end `unseen_floor`, `robot check`).
- **The window follows the robot** (`cell_map_follow()`, inside `cell_map_add()`): it is
  3 × 3 tiles of 2 × 2 m, the robot in the middle tile; when the robot is more than
  0.5 m out of the middle tile (within ~1.5 m of the window's edge) it scrolls by a
  whole tile, so its corner is always on the 10 cm grid and nothing is resampled.
  **On the robot only the window is kept:** what scrolls out is forgotten, what
  scrolls in starts unknown. `map` sends the window to the PC (9 map parts, bulk).
- **The whole-house map** (`house_map`) runs only on the PC, in the helper program
  (`cell_map_keep_tiles()` hooks it in): each 10 cm column's class in 2 × 2 m tiles;
  what scrolls out is kept, what scrolls in starts from it (1/15 confident: any
  measurement overrides it). The window is the truth where it knows something; an
  unknown column keeps the stored one.
- **Cost:** the worst frame ~27 ms on the robot (measured at 15 Hz; a frame now
  comes every 100 ms, so the map takes less of the loop).
- **Known limits of floor first:** standing still the ToF can't see the floor closer
  than ~27 cm ahead of the centre, nor much beside the robot from close; so a drive
  may be refused for floor not seen yet: a 30° turn and back shows it (15 Nov).

**Known limits:** under a table top ~0.8 m away a few false blocked columns
(driving closer clears them); a small hole next to floor gets some floor hits;
standing still the floor is seen only in rings (~25-33, 33-48, 48-95 cm from the
centre, and row 5's from ~95 cm). The ToF first sees the floor ~25 cm ahead of the
centre (15 cm ahead of the front edge): from the robot's 15 cm floor circle to there the floor isn't
seen standing still. A table top 6 cm above the ToF (15-20 cm) seen from ~0.6 m:
row 4 grazes its underside where row 3 sees its edge, so its front columns show
blocked, not overhang (host test, `test_cell_map`); far walls
(beyond ~2 m) are weak and patchy; roll is not used (turning, the robot rolls
3-5°); a single echo can make a one-frame
blip that the next rays through it clear; beyond ~1 m, reflections in the waxed
floor give "no floor"; objects under 3 cm are ground by design.

### Watch (`watch`; inside it `watch_tof`, `watch_camera`, `change_grid`, `tracker`)

`watch.h` is the one interface for watching: `watch_add()` takes every posed frame
of the watch use, `watch_update()` the camera's frames every loop; it logs the
movement (only while watching) and gives behaviour the biggest movement
(`watch_strongest()`). `watch_sees()` says whether a sensor sees a change now (the
VL53, the camera, the light; only while the robot stands still), for `guard`. The rest
are its inside parts; nothing else calls them.
Both detectors score cells in a **`change_grid`**: a cell has moved when it differs
in 2 of the last 4 frames next to another such cell, or in 3 alone (frames, not
time: how many readings agree; 0.4 s at the VL53's 10 Hz); moved cells
that touch form blobs, reported as `watch_observation_t` (direction, extent, range if
known, strength).

- **`watch_tof`** (the VL53; watches still **and while turning in place**): the
  background is kept per world direction, not per zone: for each zone row, 256
  bins of 1.4° around the robot, each "free up to this distance". A zone's reading
  is a lower bound for every bin its cone swept during the frame (the frame's yaw
  ± half its turn), so two agreeing readings
  fill or raise a bin. A zone is predicted from the nearest bin it swept (1° wider
  for heading error); it differs when it reads clearly closer (8 cm, or 8 % if
  more). A still view is known after 2 frames, and after a scan every direction:
  no learning after a stop. Something nearer that stays put for 1 s becomes
  background (pinned: raised again only after 10 s of farther readings). Farther
  readings are never movement. Turning means faster than 15°/s during a frame;
  then the floor rows tell nothing. Its times are times: each frame's own period
  turns them into frame counts (1 s is 10 frames at 10 Hz). A frame without a
  pose counts as where the last one was, not turning. **It doesn't see movement
  beyond ~2.54 m:** the watch use's distances end there, so someone at 2.7 m in
  front of a wall at 3.5 m reads "beyond" like the wall (accepted, 7 Nov). All bins
  are forgotten after 10 cm of driving.
- **`watch_camera`** (the camera; watches **only while still**; its f from the
  mounting, `watch_init()`): each 8 × 8-pixel
  block of the image (20 × 15) learns its brightness and noise over 1 s after
  every stop, with the exposure held. A block differs when it is off its
  background by clearly more than its noise; one steady for 1 s has stopped and
  becomes background. The exposure is changed only when calm (nothing moved for
  5 s, or after 30 s), then the view is learned again.
- **`tracker`**: follows one target in the VL53's blobs (its direction, range and
  angular speed from the last 0.75 s, at least 0.15 s of it; lost after 0.5 s,
  left the view, about to leave). **It is only logged**:
  behaviour uses the biggest movement, not the tracker.
- **The light** (`watch_light()`, inside `watch.c`; lux from the colour sensor, ~2.5
  readings a second): it has changed when it is 30 % (at least 1 lux) off its slow
  average (~8 s) in 2 readings in a row, both brighter or both darker. The new
  brightness is then normal. Dusk is too slow to count. It starts again after every
  move. 30 % is a first guess.

### Guard (`guard`)

Why it is built so, and its robot test: [GUARD.md](GUARD.md).

`guard <s> [tof] [camera] [light]`: the robot stands still, motors off, until one of
these sensors sees a change (`watch_sees()`; none named: any), or the time is over (at
most 1 h). It never drives and decides nothing: the agent does.
- **A change:** it prints what each sensor saw (the movement log's line, or "Light
  changed: 20.0 lux, was 100.0 lux") and asks for a snapshot under its own command
  number. So its answer is a snap's, with the snapshot's number.
- **Time over:** "ok" without a snapshot.
- **Ended:** a move, `stop`, `mode idle` or another guard ends it ("stopped", answered
  first); `guard 0` only ends it.
- It is not a move: no frames or imu records go to the PC, however long it takes.
- On the PC the queue (`api/queue.ts`) sends `guard 0` when another command comes while
  a guard runs, then runs that command. A guard the robot lost (it restarted) is
  answered "failed".

### Camera features (`vision`)

Milestone V1 of [archive/CAMERA_MOTION_PLAN.md](archive/CAMERA_MOTION_PLAN.md):
corners found in the camera image and followed from frame to frame, on core 0, on
every 3rd camera frame (~8 a second) and on the frame a snapshot needs. Each
processed frame is one record (`vision_frame_t`): every feature's place (sub-pixel),
its measured move since the previous processed frame, the match's score, its
row's time; per 20 × 20 px region the texture, brightness and median move. Nothing
is interpreted: the robot's own turn is for readers to remove (V2's `ego`). Nothing
reads it yet but snapshots and `v`.

- **Finding:** FAST-9 corners in each 20 × 20 px cell with fewer than 2 features
  (the threshold lowered until a few come up, never below 3 × the pixel noise at
  the gain in use), the best by Shi-Tomasi score (7 × 7) at least 6 px from other
  features; at most 96, none within 8 px of the image's edge.
- **Following:** each feature's 8 × 8 template is searched ±8 px around its last
  place moved by its own last measured move, coarse on the half-size image, then at
  full size; the sub-pixel part by a parabola and Lucas-Kanade steps. Taken when
  the ZNCC (blind to gain and offset: exposure steps don't break tracks) is ≥ 0.8
  and clearly better than the second-best place (≥ 0.05: repeated patterns fail);
  a best place on the search window's edge isn't taken. Not found: MISSED (up to 2
  frames in a row), then LOST; one that would leave the image: LOST and
  LEFT_IMAGE. A template is taken again when the feature has moved 1 px from where
  it was taken or matches less than 0.9, so a still scene's features don't wander.
- **Pixel noise per gain** is a guess (1 + 0.15 × gain grey levels) until measured.
- **Cost:** 0.2 ms a frame on the Mac; on the robot `v` says. ~30 KB of RAM.

### Modes (`mode`)

Who chooses the robot's actions. **Manual** (after power-up): the operator, by
commands. **Idle** (after a stop): nobody, the robot stands with the motors off; a
move in idle switches to manual. `mode idle|manual` sets it. The mode changes
nothing else yet; later modes (sentry, explore) will choose actions themselves.

### Snapshots (`snapshot`)

What the robot knows at one moment, sent to the server when a command asks (the
API asks after every move) and when a server connects: the boot id and build (given
by `main.c`: `snapshot_init()`), the pose, the move that ended and how (its end word,
as the answer's), the running move, the mode, the last ToF frame **as a compact frame
packed for the snapshot use** (its pose in it; 277 B), the last camera frame
(160 × 120) and its features, and the colour sensor's last reading. **No map:** the
PC builds its maps from the stored ToF frames. No sensor geometry: the PC has the
boot's mounting. ~21.7 KB. Built into one static 22 KB buffer; one asked for while the last
is going out is built when it has gone; without a server none is built. A snapshot
waits up to 0.3 s for `vision` to process the frame it shows, so the features are
that picture's. It goes to the PC in snapshot parts (≤ 1400 B each) on `link_pc`'s
bulk lane; a part the lane has no room for waits, none is dropped; a snapshot cut
by a lost connection is not sent again (the new connection gets its own). A
command's snapshot is answered once every part has been handed to TCP on a
connection that is still up, so on one connection its answer always follows it;
if the connection goes before the parts arrived, the server's runner says "the
snapshot wasn't stored". The layout is the `snapshot_*_t` structs in `snapshot.c` (sections, CRC-32
from `common/crc32.h`; version 3), read by `pc/robot/src/snapshot.ts`, which refuses another version.

### Moves (`move`)

Each action is a **move**, the unit the PC stores (`move.h`). `move` owns its phases;
the action's own code (`behaviour`) runs inside the act phase, given to
`move_start()` as three functions (begin, step, end), so `move` knows no action:
- **start**: the motors on; the PC gets **move start** (move number, command number,
  kind, its parameter, PicoA's time, the still times) and from now until the end
  every ToF frame (`move_tof()`, the map use's compact format, bulk lane, under the
  move's number) and every imu record (`move_imu()`), 10 to an **imu batch** (bulk
  lane, under the move's number). A gap between two records (one lost on the way from PicoB) or a step back
  starts a new batch, so a batch's records are evenly spaced. The robot must stand
  still within 3 s, else the move ends "no_start".
- **pre**: it stands still `pre_ms` (200 ms; `set pre_ms`), motors on, not driving.
- **act**: the action drives until it says done (or done before an obstacle).
- **post**: it stands still `post_ms` (200 ms; `set post_ms`) and until PicoB says
  still (at most 3 s). This is the only settling after an action.
- **end**: the last imu batch goes, however few records it has; the motors off; the
  PC gets **move end**: how it ended (the answer's end word), the frames sent and
  dropped (the bulk lane full, or no server), how far it went and turned, the imu
  batches sent and dropped. The console says
  "Drive 12: 41 ToF frames sent, 0 dropped; 43 imu batches sent, 0 dropped".

A stop, PicoB lost or PicoB's safety stop ends a move at once, in any phase; a new
move replaces the running one (the motors stay on). A move that can't start (blocked
from the start, a goal already reached) is numbered and sends its start and end at
once, with no phases, frames or imu batches (`move_refused()`; its start says "refused", so the
PC keeps the running move open); a running move goes on. One
command is one move: a go to (turn, then drive) is one move; `robot steer r30 d50`
is two commands, so two moves, each standing still before and after. A watch is a
move like the others. `move_next_ended()` gives each ended move's record, oldest first (commands answer each:
a refused move and the running one can end in the same loop); `move_endings()` the last
one's (the snapshot's head names it); `move_running()` the running move's kind for
the status.

### Actions (`behaviour`)

How each action drives, inside its move (above): one at a time, started by a command;
a new one replaces the running one, `stop` stops it (`move_stop()`). When its move
ends done or before an obstacle it prints what odometry measured. Kinds in the data:
drive, rotate, goto, watch.

- **Drive** (`drive <cm>`): straight, negative = back, at ≤ 10 cm/s, slowing near
  the end. It stops where `room` says (the map section: before an obstacle, or
  forward before floor not seen yet), checked every loop while driving, slowing near
  the stop point. Backwards only what the map already has stops it (the VL53 looks
  forward).
- **Rotate** (`rotate <deg>`): in place, + = left. A scan is `rotate 390` (the map is
  fed from every frame anyway).
- **Watch** (`watch <s>`): turns towards the biggest VL53 movement and follows
  it: its angular speed (a line through the last 0.5 s) plus 2 × the angle still
  to go, at most ~29°/s; starts when it is 8° off, stops within 3° once it is
  about still, never turns past where it was last seen. A one-zone movement at the
  edge of the view is inspected too.
- **Go to** (`goto <x> <y>`, or a click on the page's map): turn in place towards the
  point, then drive straight to it at ≤ 10 cm/s, steering a little to keep it
  ahead, stopping where it is (measured along the way) or 15 cm before an obstacle
  on the map, as Drive. The goal is a point in the map frame; the robot works out the turn and the distance
  from its own pose.

Speeds come from `motion.h`. The decision "one owner of the wheels" isn't built
yet: `behaviour` drives, and `commands` switches the motors off on stop.

### Commands (`commands`)

One command message from the PC each (its number and its text, `drive 50`; from the
server's API, which numbers them), or one line `"<command> [#<n>]"` typed on USB
(for debugging); nothing is done or printed by itself. `drive <cm>`, `rotate
<deg>`, `goto <x cm> <y cm>` (a point at most 3 m from the robot), `watch <s>`,
`guard <s> [sensors]` (above),
`snap`, `map` (the window to the PC), `clear_map`, `get` and `set <name> <value>`
(PicoA's settings: `pre_ms`, `post_ms`, the moves' still times, 0-2000, from the next
move on), `picob <text>` (one of PicoB's commands, passed on; answered when PicoB has), `correct <x mm>
<y mm> <yaw 0.01°>` (the PC's correction, below), `mode idle|manual`, `stop` (motors
off, mode idle), `status` (pose, the correction, PicoB link, WiFi and the lanes, loop
time over 10 s, RAM free, mode, snapshots, moves ended and the still times, imu
records from PicoB and those not taken in time: printed). The limits are in
`commands.h` (the API reads them). Each is answered when it has ended, by an answer
message: its number, how it ended (ok, obstacle, unseen_floor, stopped, replaced,
tilt, wheels, no_drive, safety, picob_lost, no_start, ended; refused with its reason: refused (not a
command), out_of_range, busy_move, busy_snapshot, busy_bulk; the robot's line names
the value and the limit), the pose, and for a move how far it went and turned, for a
go to the goal's distance, for a snapshot its number; a move is answered from its
record (`move_endings()`), each command's before the next can end another.
`clear_map` also sends "map cleared".
- **`correct`** sets the correction the robot applies to every pose from then on
  (`pose_correct()` moves its pose history, `body_correct()` the kept reports and
  each new one: the one place); it replaces, never adds. It sends "corrected", then
  the answer, so everything after "corrected" is corrected by it. Refused while a
  move runs, a snapshot is asked for or going out, or the bulk lane holds anything
  ("corrected" goes on control and would overtake older frames). Sent again on
  every new connection (if not 0).
`commands_status()` fills the status `link_pc` sends (pose, mode, running move).

### The link to the PC (`link_pc`, `wire`)

**`wire`** (`wire.h`) is the only code that knows the bytes: the envelope
`[type 1 B][length 2 B][payload]` and every payload but the ToF frame's (that is
`tof_format`'s; the table takes the ToF types from `tof_format_message_type()`,
and `wire_check()` finds a collision). Pure functions. Its twin on the PC is
`wire.ts`; both are checked against the same golden bytes
(`picoA/app/test/data/wire_golden.hex`, a compact tof frame at its limits among
them). `WIRE_VERSION` (8) is in hello.

| Type | Message | Lane | Payload |
|---|---|---|---|
| 0x01 | hello | control | wire version, boot id, build (29 B) |
| 0x02 | console | control | one printed line, ≤ 240 B |
| 0x03 | answer | control | command number, end, which fields, x, y, yaw, moved, rotated, goal, snapshot (34 B) |
| 0x04 | status | control | x, y, yaw, mode, the running move, WiFi dBm (33 B) |
| 0x05 | map cleared | control | none |
| 0x06 | move start | control | move n, command n, kind, parameter, t_us, pre_ms, post_ms, flags (refused) (26 B) |
| 0x07 | move end | control | move n, end, t_us, frames sent, dropped, moved, rotated, imu batches sent, dropped (37 B) |
| 0x08 | corrected | control | the correction applied from now on: x, y, yaw (12 B) |
| 0x10 | snapshot part | bulk | 1-1400 B of a snapshot |
| 0x11 | imu batch | bulk | move n, the first record's t_us, period µs, count; per record acceleration and gyro x, y, z, int16 counts (15 + 12 × 1-10 B; only during a move) |
| 0x12 | map part | bulk | part 0-8, the window's corner, 1200 cell bytes (1205 B; `map`) |
| 0x40 | tof compact | bulk | move n, t_us, a compact tof frame, the map use's (12 + 277 B; only during a move) |
| 0x20 | command | to the robot | number, text (≤ 46 B) |
| 0x21 | heartbeat | to the robot | none |

**`link_pc`** (`link_pc.h`) is the only code that knows lwIP and TCP. It joins the
network in `wifi_config.h` (git-ignored; copy `wifi_config.example.h`), finds the
server by its UDP announcements (or `WIFI_SERVER_IP`), keeps one TCP connection
(port 4211) and reconnects by itself; losing it doesn't stop the robot. Its
interface: `link_pc_send_control()`, `link_pc_send_bulk()` (whole messages from wire's
encoders), `link_pc_received()` (the next command), `link_pc_connection()` (a number
that changes with each connection), `link_bulk_state()` (a bulk message's ticket:
queued, sent, or lost with its connection), and status, which it sends
itself every 0.25 s while connected (filled by `commands_status()`, the WiFi signal
added).

- **Hello first** on each connection, then what waits.
- **Everything printed** goes as console messages, one per line (a longer line as
  several), next to USB, which stays plain text.
- **Control lane** (16 KB): sent first. Never blocks the robot (a blocked loop would
  starve PicoB's drive commands): when full, the oldest console lines and statuses
  go to make room (counted); answers, hello and map cleared never go (if only they
  filled it, a new one would be refused and counted: 442 answers). It keeps
  filling while no server listens (the newest 16 KB) and goes out on the next
  connection; with WiFi off or unavailable (no network set) nothing is kept. A newer status replaces one still waiting.
- **Bulk lane** (40 KB ring): first in, first out; handed to TCP only while control
  is empty, one whole message at a time, with at most ~5.6 KB unacknowledged, so a
  control message waits behind at most that. Droppable messages (tof frames, imu
  batches) are dropped and counted when it is full and never take its last ~1.5 KB,
  so a snapshot part always gets in next; a part that doesn't fit is refused and
  its sender tries again. A lost connection drops what is queued (frames counted).
- **Hello refused by TCP** (out of memory): the connection is closed and the server
  looked for again at once (counted as a write error).
- **From the PC:** commands and a heartbeat every 2 s. Nothing heard for 30 s: the
  connection is closed and the server looked for again; so are bytes that aren't a
  message the robot takes. After 6 s of nothing the server says "nothing from the
  robot for N s; the connection is open" (in the log and the status pill), and
  "data again" when bytes come.
- lwIP runs in the background interrupt (`lwipopts.h`): TCP's send buffer 16
  segments (~23 KB), `MEM_SIZE` 44000, `TCP_SND_QUEUELEN` 64, `MEMP_NUM_TCP_SEG` 66.
- The UDP socket only hears the server's announcements; nothing goes out on it.
- A move's end travels on control and can arrive before its last frames (bulk): each
  tof frame and imu batch names its move, so the PC files late ones right. A batch's records are evenly spaced: record i at
  the first's time + i × the period (the encoder takes it from the first and last
  record's times).

### Budgets

- **RAM:** everything is static, no `malloc`. ~87 KB free of 512 (`status` prints
  it; computed from the build after step 6: the snapshot buffer 22 KB, vision ~30 KB,
  the bulk lane 40 KB, the control lane 16 KB, lwIP's send buffer; no whole-house
  map on the robot).
- **Loop:** mean ~60 µs, worst ~29 ms (a map frame, measured at 15 Hz); a ToF frame every 100 ms, DRIVE
  every 50 ms (PicoB stops after 250 ms), 16 odometry reports kept (320 ms), 32 imu
  records (~300 ms). The UART's receive buffer (1 KB) holds ~230 ms of PicoB's messages.
- **To the PC while moving:** tof frames ~2.9 KB/s, imu batches ~1.4 KB/s (10 a
  second, 138 B each), status ~0.2 KB/s.
- **Stack:** core 0 ~6.4 KB worst case of the 8 KB it can use (both scratch banks;
  `watch_tof_add()` keeps 4.3 KB on the stack, its blobs included; the pipeline's
  frames are static).
  `tools/stack_depth.py` computes it from the call graph.

## 5. The PC (`pc/robot/`)

Node 24, TypeScript run directly; `npm start` serves http://127.0.0.1:8081/.

- **`main.ts`, `link.ts`, `wire.ts`**: the server. `link.ts` announces it on the
  network (or only to `ANNOUNCE_TO`, for a test server), accepts PicoA's connection
  and turns its messages into events: hello (the boot; a robot of another wire
  version is refused, with a log line saying so, once per robot address and
  version), console lines, status (the pose), answers (done records), map cleared,
  move start and end, tof frames, imu batches, whole snapshots (put together from their parts),
  each in the order it came; it sends command messages and a heartbeat every 2 s.
  `wire.ts` is the twin of the robot's `wire` (the bytes), `tof_format.ts` of
  `tof_format` (unpacks a compact frame, and packs it again to the same bytes for
  the fake robot). `main.ts` passes the log, the robot's status, poses and new
  snapshots to the pages (WebSocket, one way), and after a start builds the newest
  boot's outline map up to its last snapshot in the background (a replay of the boot:
  ~35 s for a long run; a log line says when), so the page usually finds it ready.
  Settings in `.env` (`.env.example`).
- **`boot.ts`**: one power-up of the robot: its id (from hello), **its own copy of
  the mounting** (`common/mounting.json` when the boot was first seen, kept with it,
  so a later calibration doesn't move what it saw), its messages numbered in the
  order they came, and **its clock**: PicoA's 32-bit µs times (wrapping every 71.6
  min, 30 s after power-up first) turned into seconds since power-up that only grow
  (each time follows the one before; how long the PC waited counts the wraps while
  it was away). A tof frame and an imu batch name their move, so a late one (after
  its move's end) is filed right; each imu record gets its time since power-up.
- **`ingest.ts`**: link.ts' events stamped by the boot and written to the store, in
  the order they came; hello opens the boot (the store keeps where it left it, so a
  restarted server goes on; the same boot's hello on a new connection keeps it as it is); a snapshot's picture goes to `recordings/camera/`;
  a picture more than 1 s older than its snapshot (the camera stopped: doc/WATCH_LIST.md) is noted in the log.
- **`store.ts`**: DuckDB, the one store, **a file of its own**:
  `recordings/robot2.duckdb` (`ROBOT_DB`, `RECORDINGS` in `.env`); the old
  `robot.duckdb` is never opened (`git checkout data-v1` looks at it). Written as each
  message arrives (what comes while a write runs goes in the next): `boots` (build,
  mounting JSON, where its clock and moves were), `moves` (start and end), `frames`
  (one per tof frame: number, move, time, pose, period, turn, flags), `zones` (one per
  zone: row, col 1-8, distance, kind, signal, sigma, targets), `imu` (one per imu
  record: move, its batch's message and place in it, time, `ax`…`gz` the raw counts in
  the sensor's axes; the boot's mounting turns them), `status` (the path driven: pose,
  mode, action, WiFi), `robot_corrections` (the correction the robot applies from a
  message on), `snapshots` (with their bytes), `snapshot_zones` (placed in the world
  when read, by the helper's rays), `snapshot_features`, the objects' tables, and
  `walls`, `wall_sightings`, `frame_poses` (the outline maps' walls, written by `robot
  walls`). Times: `t_us` PicoA's as sent, `t_s` since power-up, `arrived_at` the PC's;
  `message_number` the order they came. Opened per operation, so the `duckdb` command line can
  use it in between. Reads: a move's frames, its imu records, a boot's messages for a
  replay, the path. **The PC works in raw odometry:** the readers for the maps
  (`framesBetween`, `snapshotsUpTo`, `snapshotFrames`, `path`, `rawPose`) give every
  pose back without the robot's correction (`correction.ts` `rawOf`); `moveFrames`
  and the replay give them as sent.
- **`api/`, `cli.ts`, `robot`**: the command API under `/api/robot/` (Hono) and the
  `robot` CLI that calls it ([CLI_API_PLAN.md](CLI_API_PLAN.md): the commands,
  answers and the design, module by module). One queue (`api/queue.ts`) for the
  page's and the CLI's commands (steer, snap, clear_map, mode, report, get, set, picob;
  stop skips it), one at a time; anything that doesn't end ok empties it; a snap after
  every move (auto_snap). Every answer is a JSON line with the same fields.
  `api/runner.ts` numbers each command, sends it and waits for its answer;
  `api/commands.ts` is the command language (`robot steer r30d50`); `api/reads.ts`
  the commands that run at once (status, map, walls, tof, camera, light, features,
  frames, imu, log, config) as JSON (`robot frames <boot> <move>` and `robot imu <boot> <move>`
  as text, `--json` for a program: the move, its frames or its imu records, and the
  imu count in both: records stored, missing (two stored records more than 1.5
  periods apart have round(gap / period) − 1 missing between them), batches; `api/frames.ts` formats them); `api/check.ts` `robot check` on the newest snapshot's map
  (the robot's stop rule through the helper; a goto's range as on the robot);
  `api/answers.ts` the answers, every refusal said in words (the rule, the value, the
  limit); `api/firmware.ts` reads the limits and the move rules from the firmware's
  headers; `api/corrections.ts` sends the PC's correction to the robot (after each
  snap and before each move, only with `robot config correct on`, off by default) and
  turns a goto's point from the map's frame into the robot's.
- **`maps/`**: the PC's own maps, built from the stored frames (in raw odometry,
  then placed by the corrected pose), the same after a server restart.
  - `cell_map.ts` + `native/cell_map_helper.c`: the robot's C map code (`cell_map.c`,
    `tof_rays.c`, `house_map.c`, `tof_format.c`, `room.c`) in a helper program built
    with cc once per server run, one per boot with its mounting: the whole-house map at
    any snapshot (`robot map [n]`, the page), the robot's stop rule for `robot check`,
    and each zone placed in the world (`rays`) for the outline maps. Built with
    `-DCELL_MAP_SEEN`, the helper also keeps each column's history (`cell_map_seen`: the
    last frame L1 and L2 were judged free and occupied with q ≥ 0.3; the robot keeps
    none), read by `seenIn(view)` for the objects.
  - `outline/`: one closed outline per height band (L1, L2, above) round the floor
    the robot has seen free, with islands; long straight edges kept as **walls** with
    how sure each is; a Kalman filter over the pose, the gyro's turn scale and band
    above's walls corrects the pose on still frames ([OUTLINE_MAP_PLAN.md](OUTLINE_MAP_PLAN.md),
    "How it fits the code" lists the files). One mapper per boot, fed each snapshot's
    frames as it comes; the log says how far the pose was corrected.
  - `correction.ts` (in `src/`): a correction (shift and turn) applied and taken off
    (`corrected`, `uncorrected`); its C twin is `picoA/app/correction.h`.
- **`sim/`**: the simulator for the map code: a made-up room, a robot with drifting
  odometry and a noisy ToF, through the real mapper (`npm run sim -- <scenario>`
  draws each step, a slider page); `npm run score` replays the stored drives with
  measured truth and the scenarios at several drifts, and scores the corrected pose
  against odometry; also the heading at camera pairs (two snapshots at one place, the
  pictures' shift the true turn: `picture_turn.ts`).
- **`log.ts`, `live.ts`**: the one log everyone sees (the robot's text, the server's
  notes, every answer with who sent it), kept for new pages and `robot log` and
  written to a file per run in `logs/`; the robot now (status, pose, the boot, the
  still times of its moves).
- **`public/app.html`, `app.js`**: the viewer and steering page at
  http://127.0.0.1:8081/. A 2D map (x up, y left, as `robot map`): the PC's cell map
  at the snapshot ("hide weak" hides columns under 10 % confident), the path driven
  up to the snapshot (from the pose lines) and where each snapshot was taken, the snapshot's ToF
  zones (sure and less sure, by height), the robot then and now; over or instead of the
  cells (toggles "cells", "outline", and per band) the PC's outline maps
  ([OUTLINE_MAP_PLAN.md](OUTLINE_MAP_PLAN.md)); the cells, the robot, the path and all
  else are placed by the PC's corrected pose, and a click to go there is turned back
  into the robot's own frame; a timeline of the boot's snapshots ("live"
  follows the newest; a new boot's first snapshot, sent when the robot connects,
  always takes over the page and ticks "live"); the camera picture with its features
  (the camera's view from the boot's own mounting), the 8 × 8 ToF grid (~ less sure, ?
  unsure, >254 beyond 2.54 m), the
  colour reading as a swatch, the pose; the log; steering through the API: Idle /
  Manual, Stop (and space), drive, rotate and watch with a box for the number,
  snapshot, clear map, status. On the live view a click on the map
  sends the robot there (`g<x>,<y>`; a refusal's why is in the log; not while the map
  is on its way). A snapshot is drawn as its parts come: the picture, the ToF grid, its
  numbers and objects at once; the outline and the cell map together when ready (the
  map's corner says "building the map…" meanwhile). The status pill: "Robot not
  connected", the robot's address, or "Server not reachable".
- **`snapshot.ts`, `snapshots_api.ts`**: a snapshot read (version 3; the ToF section a
  compact frame; no map), stored with its bytes, each camera picture as
  `recordings/camera/<folder>/<sequence>.png` (map pictures from `robot map --png` in
  `recordings/map/<folder>/`). `/api/mounting?boot=` gives the boot's own mounting.
- **`boot_folders.ts`**: the robot names each boot with a random 8-hex boot id (it
  has no clock); the folders under `recordings/` are named by when the PC first saw
  the boot, `YYYYMMDDHHMM` (local). `recordings/boots.json` maps boot id to folder
  name; read once at start, the last boot's folder remembered, written only when a
  new boot appears (named when its first snapshot arrives; a name already taken is
  an error). The database and the API keep the boot id; the page's Boot dropdown
  shows the folder name (`/api/boots` sends it as `folder`; `robot frames` takes
  either);
  `snapshots.image` holds the picture's path, so the page's `/camera/<boot>/<sequence>.png`
  reads it from there.
- **`objects/`**: objects on the map from the camera ([OBJECTS_PLAN.md](OBJECTS_PLAN.md)).
  `robot detect [n]` sends the snapshot's picture to a vision model on an
  OpenAI-compatible server (`MODEL_API`, default http://127.0.0.1:8080, llama.cpp's
  router; `MODEL`, default `gemma-4-26b`; loaded on the first request if it isn't;
  thinking at most `REASONING_BUDGET` tokens, or `--reasoning-budget=N`),
  with a system prompt that asks for the bottom edge exactly where the object meets
  the floor (`session.ts`). One prompt per model, picked by `MODEL`'s name:
  `system_prompt_gemma4.md` (boxes y first on 0-1000) and `system_prompt_qwen.md` (x
  first, shown only by its example, in the picture's 160 × 120 pixels). Qwen's boxes
  are turned into Gemma's form as they arrive, so the database and everything after
  see them y first on 0-1000. The model answers by calling `report_objects` with
  `{label, bbox: [ymin, xmin, ymax, xmax]}` on 0-1000; a fixed list of labels
  (`labels.ts`: chair, table, sofa, door, wall, plant, shelf, cabinet, box, object).
  Wrong calls go back with what to fix (3 corrections), no call gets a reminder (3),
  the first empty list is pushed back once. Gemma gets the picture enlarged 4.8×
  (768 × 576, nearest neighbour: `session.ts` `enlarged()`), Qwen the raw one.
  `robot detect_all [--from=n]` runs detect without thinking on every snapshot of the
  newest boot that has no run yet, one JSON line each as it ends (`StreamedAnswer`,
  `api/reads.ts`), then the sum. `place.ts` puts a box's bottom edge on the floor
  through the camera (the boot's own copy of the mounting; its numbers in
  [CAMERA_PARAMS.md](CAMERA_PARAMS.md)) and the pose and pitch: the camera's distance
  to its front edge and its width; camera only. It also says the box's `size`: its
  width against its label's (`TYPICAL_SIZE`): `too_small` under half the smallest,
  `too_big` over twice the largest, `unknown` when not on the floor or cut at a side;
  only shown (`robot detect`, `robot objects`, grey on the page), nothing left out.
  `db.ts`: `detect_runs` and `detections` in DuckDB; a new run on a snapshot replaces
  the old. **Objects are not stored:** `objectsAt` works them out on every read
  ([OBJECT_PLACING_PLAN.md](OBJECT_PLACING_PLAN.md), MVP): the boot's boxes up to the
  snapshot, each with its snapshot's raw pose corrected by the PC's correction then
  (`outlines.correction`), go to `link.ts` `objectsOf`, in snapshot order. A box over
  2.5 m away is left out (its distance too rough). Each box 15 cm wide or more joins the
  object whose point it fits (the gate: its bearing within the box's edges, its range
  near the box's distance; never two boxes of one picture) or starts a new one. Then
  each narrower box (a leg, a sliver) joins the object whose rectangle holds its floor
  point, also from that object's own picture, without changing its point, size or label;
  else it is left out (`robot objects`: `left_out`). The object's point is the least-squares fit of its boxes' middle rays and
  distances, a stand (snapshots within 10 cm and 10°) counting once; its rectangle is
  as wide as its boxes' median (at least the label's smallest, `labels.ts`
  `TYPICAL_SIZE`) and as deep as it is wide, within the label's depth range (the gate
  uses the same depth), its front edge square to the mean view (wide boxes only:
  `shapeOf`); then `fit.ts` fits it to the PC's cell map at the snapshot
  (`maps/cell_map.ts` `blockedIn`: blocked and free cells): options turned (0-150°,
  and along long walls of the outline map), moved ±20 cm along and ±10 cm across the
  view, and for a near box cut at the top also read with its bottom edge as the back,
  each scored by the occupied cells it covers inside the object's wedges less a tenth of
  the free ones, less costs for moving and for odd turns; it replaces the camera's only
  with 2 more occupied cells (`robot objects`: `fit`, `cells`, `unconfirmed` when mostly
  free floor); the best 4 distinct options are kept for the model (step 3b);
  each object counts its misses: the stands whose camera, after its first box, saw its
  point (in view, 0.4-2.5 m, nothing blocked between on the cell map at the snapshot)
  in a snapshot detect ran on (ok) and found no box in its gate (`robot objects`:
  `missed`, `missed_since_seen`, `last_seen`; the page: "missed 3×"); nothing is removed; sure when seen from two stands 20° apart, else maybe. Left out: doors,
  doorways, persons, animals, boxes not on the floor. The model's stored answers
  (`object_answers`, `db.ts` `sameAnswersOf`) join objects it called the same and set
  labels (`link.ts` `joinBySame`); a pair of objects within 50 cm with no answer is a
  question (`Linked.questions`, the object `unasked`), asked only by `robot
  objects_ask` (`same.ts`: each side's two views cropped and zoomed, `crop.ts`; the tool
  `decide`). An answer is keyed by both sides' sightings, so a new sighting makes it a
  new question. A new correction or calibration moves every object without asking the
  model. `robot detect_save <n>
  --by=<name> '<json>'` saves boxes found elsewhere (an outside agent that looked at
  `robot camera n`), the JSON as `report_objects` takes it. `robot detect` saves
  through the same `detectSave` (`api.ts`): checked, saved; `model` is who
  found them (`--by`), and an outside agent leaves prompt version, thinking, seconds,
  turns and the conversation null (a program may send them in the JSON). The CLI
  passes `--name=value` flags as `?name=value`. `robot objects [n]` gives snapshot
  n's run and boxes and the boot's objects up to n (`--transcript`: the
  conversation). The page draws the shown snapshot's boxes on the camera picture and
  one rectangle per object on the map as it comes, without correcting it again
  (`/api/snapshots/<boot>/<sequence>/objects`; `?snapshot=<n>` opens a snapshot).
- **The page without the robot:** `npm run fakerobot -- <boot>` connects to a
  server as the robot does and speaks the wire: it replays the stored boot's
  messages (moves, frames, imu batches, statuses, snapshots, in the order they came; `--speed=`),
  then answers every command (hello, console lines, status, a move start and end
  for each move, map cleared), drives its pose at the robot's speeds, and sends the
  boot's snapshots, in parts, one after another when asked for one; it takes `correct`
  and refuses a goto out of range, as the robot (`FakeRobot`, also used by
  `fakerobot.test.ts`).
- `recordings/` is git-ignored.

`pc/bringup/` is the bring-up viewer (camera, ToF, colour sensor over USB) for the
`picoA_bringup` firmware.

## 6. Tests and tools

- `./run_tests.sh`: host tests of every module above on the Mac, with fakes for
  the hardware and a simulated room (`test_behaviour`, `test_cell_map`; frames go
  through packing and unpacking as on the robot), the ToF pipeline's parts
  (`test_tof` against a fake sensor, `test_tof_rays`, `test_tof_format` at its
  limits, the stamp in `test_pose`, `test_watch` end to end), plus the
  map on five recorded scans (`test_map_replay`: the cup, box, chair and cupboard
  must be found; one target per zone, `frames_file.h`; data in `picoA/app/test/data/`), the window following the robot down
  a simulated hallway, camera features on synthetic frames (`test_vision`), and the
  snapshots as the PC reads them (`test_snapshot`, whose file the PC's test reads;
  its parts waiting for room), the wire
  (`test_wire`: every message, the envelope's errors, the golden bytes
  `picoA/app/test/data/wire_golden.hex` that `wire.test.ts` checks too), the link to
  the PC (`test_link_pc`, against a fake WiFi chip and lwIP: hello first, the lanes'
  order, drops and counts, console under load, reconnecting) and the commands over
  it (`test_commands`: guard with the real `guard.c`, answers, each refusal's reason, a go to's range from the robot,
  map cleared, set and get, picob, correct, status), the floor-first stop
  (`test_cell_map`), the correction on the robot (`test_body`, `test_pose`), a move's
  phases and messages (`test_move`: pre and post with the fake clock, frames in start,
  act and post, still before the
  motors drive, post the only settling, stops in pre and post, a watch as a move,
  frames only during a move, dropped and counted; imu batches of 10, the last at the
  end, a gap starting a new one, dropped and counted; `test_behaviour` runs every action
  through the real `move`), PicoB's imu records (`test_odometry`: averaging, rounding,
  the int16 limits, 104 a second, time stamps across the wrap; `test_brain`: sent as
  made, only once greeted) and their way through `body` (`test_body`: PicoA's clock
  within 0.1 ms, across both clocks' wraps); `test_imu_path` runs the whole way
  end to end (PicoB's real odometry and brain in a file of their own, the link
  messages passed over, PicoA's real body, pipeline, move and wire): every record of
  a move once, in order, unchanged, within 0.5 ms on PicoA's clock across its wrap;
  `link_test` also overruns the receive buffer (counted lost). First it
  makes `build/host/robot_mounting.h` from `common/mounting.json` and checks it
  holds the file's numbers (`test_mounting`) and that a missing field stops it;
  the simulated rooms use the robot's mounting, the recorded scans the one from
  before the lift.
- `npm test` and `npm run typecheck` in `pc/robot/`: also the API (the steering
  language, the queue and runner, `robot check`, the reads and the routes end to end),
  the wire and the compact tof frame against the golden bytes, `link.ts` with a robot
  played on localhost (TCP chunks split and merged, moves and frames in order,
  another wire version refused), `boot.ts`' clock across the wrap (from 30 s before
  it), the store (moves, frames, zones, imu records written and read, late frames and
  imu batches under their move, each boot's own mounting, a restarted server, the old
  database never opened), `robot frames` and `robot imu` as text and JSON (dropped and
  lost frames and batches), `ingest.ts` end to end (a refused move during a running
  one, the same boot's second hello, a late imu batch), and the fake robot end to end
  with the link and the runner, and replaying a stored boot (imu batches too) into a
  second database; the PC's maps (`maps/cell_map.test.ts` against the robot's own
  code; `maps/outline/*.test.ts`: sights, border, shape, walls, the pose check) and
  the simulator's scenarios run as tests with numbers checked (`sim/sim.test.ts`:
  outlines closed, walls on the true walls, the corrected pose against odometry, the
  turn scale learnt, removal); the correction sent and taken (`api/corrections.test.ts`,
  `correction.test.ts` with the C twin's shared sample).
- `npm run score` in `pc/robot/`: the corrected pose against measured truth on the
  stored drives, the heading against the camera at snapshot pairs taken at one place,
  and the simulator at several drifts (not a pass/fail test: a change
  to the pose check is kept if it scores better).
- `tools/lint.sh`: cppcheck, ESLint, tsc.
- `tools/stack_depth.py`: worst-case stack from GCC's call graph.

## 7. Decisions (Daniel)

Rules the code follows; change them only with Daniel's word.

**The robot:**
- **Floor first:** the robot drives forward only onto floor it has seen (within 25 cm,
  under its own width); a 35 cm circle round it counts as seen at power-up and on
  `clear_map`. The robot keeps only its 6 × 6 m window; the whole-house map is the
  PC's.
- Robot height 13 cm (measured 8 Nov, after the PCB was raised), no extra clearance margin. Footprint 23.5 cm wide × 19 cm
  long, front edge 9.5 cm ahead of the centre.
- The ground band is −7…+3 cm: anything under 3 cm is ground and driven over.
  Everything above is an obstacle. **No floor learning.**
- Drivable = floor seen in the ground cell, 3-13 cm and 13-23 cm free. L2 cells
  within 25 cm of the robot, never seen by any zone, count as free.
- The map: 9 rays per zone, the best measurement wins; a reading judged as a whole,
  and a detection marks every cell its rays end in, as sure as the whole reading.
  Not: adding up evidence over frames or over rays, one ray per zone.
- No climbing worries for now: the robot drives slowly in controlled rooms.

**Commands:**
- **The robot does nothing by itself:** manual with the motors off after power-up
  and after a reset, no start-up scan.
- Modes: idle and manual; set, not switched. A click on the map steers only on the
  live view.
- The commands and decisions of 14 Oct: [CLI_API_PLAN.md](CLI_API_PLAN.md). One
  command, one operation, each with its number required; no test-only actions.
- Motors off at the end of every action; stop stops (and empties the queue).
- Commands come only from the API (USB typing is for debugging).
- drive stops 15 cm before an obstacle on the map (blocked, overhang and no-floor
  cells; forward also floor not seen yet), other unknown cells count as free. Its
  braking and brief speed-up when a closer reading moves the stop point back are
  fine as they are.
- A go to's point is at most 3 m from the robot, else refused.
- Whatever can't happen, the robot and the PC say why: which rule, which value,
  which limit (15 Nov).

**Movement and watching:**
- Movement is detected while still and while turning, against a background kept
  per world direction; no learning after a stop.
- Watching follows the biggest movement: no predicting where it goes, no turning
  ahead of it; its measured angular speed may be used, never overshoot.
- Movement at the edge of the view is inspected (a one-zone blob turns the robot).

**Data:**
- After every move the API asks for a snapshot, which goes to the PC over TCP (14 Oct): pose, camera
  picture and features, one VL53 frame (compact), the colour reading. No map: the PC
  builds its maps from the stored frames.
- Data flow (7 Nov, [DATA_FLOW_PLAN.md](DATA_FLOW_PLAN.md)): the robot sends what it
  measures only during moves (each still 200 ms before and after), packed small, on
  the one TCP connection; DuckDB is the one store, no raw files; a new data format
  gets a new database file. Hypotheses and map changes are tested on what is stored.
- The map window is the truth over the whole-house map where it knows something;
  unknown keeps the old column (the PC's helper).
- The PC's pose correction from the walls is sent to the robot only with `robot
  config correct on`; it is off (16 Nov): the robot avoids obstacles with its own
  recent map, the correction is for the PC's map and places seen long ago. Past
  frames are never moved by a correction.
- Recordings stay out of git.
- Camera pictures go to the server at 160 × 120, never larger (in snapshots); the
  server does all image recognition (not built yet). Camera
  features go to the server too and are not kept on the robot; the camera's movement
  detection will be one reader of a feature record
  ([archive/CAMERA_MOTION_PLAN.md](archive/CAMERA_MOTION_PLAN.md)).
- Camera while watching: sharp and dark rather than noisy (exposure ≤ 10 ms, gain
  ≤ 8). For the camera work; the driver doesn't cap it yet.
- Frames dropped during a move are counted per move (move end); none should be.
