# RoboCar

Firmware for a fully autonomous robot car on two Pico 2 boards and a custom PCB.
PCB bring-up is complete (tag `pcb-bringup-v1`): every connected part was
verified with the bring-up firmware and viewer ([doc/BRINGUP.md](doc/BRINGUP.md)). The robot
firmware (`app/` per Pico) maps its surroundings with a ToF sensor, watches for
movement and turns to follow it, and drives on command; PicoA (a Pico 2 W) sends
its console, its moves with their ToF frames and imu records (PicoB's IMU, 104 a
second) and its snapshots over WiFi to a server on the PC, which stores them in DuckDB
and builds its own maps from them: the whole-house cell map and the outline maps,
whose walls also correct the pose. The code is the source of truth for configuration
and protocol details.

**Start here:** [doc/ARCHITECTURE.md](doc/ARCHITECTURE.md) (how the robot works,
module by module, and Daniel's decisions), [doc/TODO.md](doc/TODO.md) (what is
left), "How we work" below. History: [doc/CHANGELOG.md](doc/CHANGELOG.md).

```
robo_car_3/
├── CMakeLists.txt       # Pico SDK setup + add_subdirectory(picoA/picoB); PICO_BOARD for both
├── pico_sdk_import.cmake
├── .vscode/             # Run / Flash / Debug ask which firmware (picoA/… or picoB/…)
├── run_tests.sh         # host tests, no Pico needed
├── doc/                 # ARCHITECTURE.md, TODO.md, CHANGELOG.md, GLOSSARY.md, WATCH_LIST.md (problems to note if seen again); archive/: the old plans
├── common/              # shared by both Picos: the inter-Pico link, the mounting (mounting.json), time/angle/statistics helpers (+ host tests)
├── tools/               # lint.sh; stack_depth.py
├── picoA/               # A1 — sensors: camera, ToF, color (MLX90640 planned)
│   ├── CMakeLists.txt   # picoA_drivers library + one executable per firmware
│   ├── drivers/         # ToF, camera (HM0360), OPT4048; lib/vl53l8cx/ = ST ULD driver
│   ├── bringup/         # camera.c: PCB test firmware (USB streaming to pc/bringup)
│   └── app/             # robot firmware, the brain
├── picoB/               # A2 — motors, encoders, IMU
│   ├── CMakeLists.txt   # picoB_drivers library + one executable per firmware
│   ├── drivers/         # imu, motor, encoder
│   ├── bringup/         # main.c: tilt -> motor test firmware
│   └── app/             # robot firmware, the body
├── pc/
│   ├── bringup/         # Node server + browser viewer for picoA_bringup
│   └── robot/           # Node server + browser console for picoA_app over WiFi
└── build/               # one build dir for all firmwares (git-ignored)
    ├── picoA/picoA_app.uf2, picoA_bringup.uf2
    └── picoB/picoB_app.uf2, picoB_bringup.uf2
```

One configure and build produces every firmware. Drivers are shared: each Pico's
`CMakeLists.txt` builds the robot firmware and the bring-up firmware from the same
`picoX_drivers` library, so the bring-up firmware keeps building and can be used
to re-test hardware (e.g. a new PCB revision).
Code shared between the Picos (the inter-Pico link; `mounting.json`, where the
sensors sit, which the build turns into `robot_mounting.h` and the PC reads; `crc32.h`; `stamp.h` time differences
across the clock's wrap, `geometry.h` bearings and angles, `statistics.h` n-th value and
median; `clock_start.h`: both Picos start their clock 30 s before
`time_us_32()` wraps, so every run crosses the wrap 30 s after power-up) is in `common/`.

## Robot firmware (`picoA_app`, `picoB_app`)

How it works, module by module: [doc/ARCHITECTURE.md](doc/ARCHITECTURE.md). In
short: the robot does nothing by itself; it is steered through the robot server's
command API ([doc/CLI_API_PLAN.md](doc/CLI_API_PLAN.md)), from the `robot` CLI
(`pc/robot/src/cli.ts`; for an agent or a person) or the page at
http://127.0.0.1:8081/, which share one queue and one log. Start the server
(`npm start` in `pc/robot/`), then, in another terminal, in `pc/robot/`:

```sh
./robot --help                # everything: the commands, the answers, the units
./robot steer r30d50          # rotate 30° left, then drive 50 cm (two moves; a snap after each)
./robot check g120,40         # what going to (120, 40) would do on the map; nothing moves
./robot map --png --lines     # the PC's map as a picture, the outline maps over it
./robot walls                 # the outline maps' walls, how sure each is
./robot snap                  # take a snapshot
./robot guard 600             # stand still until something changes (at most 10 min), then a snapshot
./robot status; ./robot map; ./robot camera
./robot frames <boot> 3       # move 3's ToF frames, from the database (--json for a program)
./robot imu <boot> 3          # move 3's imu records (the IMU's raw counts, 104 a second)
./robot set pre_ms 300        # stand still 300 ms before each move (post_ms: after; 200 each); robot get
./robot picob report          # PicoB's own numbers (the tilt watch); picob get, picob set <name> <value>
./robot stop
```

Every answer is JSON, e.g. `{"command":"steer d50","result":"ok","pose":{"x":51,"y":0,"yaw":0},"moved":50,"rotated":0}`.
After every move a snapshot (pose, camera picture and features, ToF frame,
colour) is stored and the PC's maps are brought up to it; the page shows any of them back in time, with the path
driven, and sends the robot where you click on the map (the arrow keys pan it, the wheel
zooms; no mouse panning, so a click is only ever a click). Each action is a move: the
robot stands still 200 ms, acts, stands still 200 ms, and sends every ToF frame and
imu record of the move; the server stores the moves, frames, imu records, statuses
and snapshots in `pc/robot/recordings/robot2.duckdb` as they arrive (`robot frames`
shows a move's frames, `robot imu` its imu records). Typed on PicoA's USB serial monitor, the same commands work for debugging
(`drive 50`, `status`).

- **Host tests:** `./run_tests.sh` runs them on the Mac, no Pico needed, and stops
  at the first failure. The fake clock starts 30 s before `time_us_32()` wraps, so
  every test crosses the wrap. `npm test` and `npm run typecheck` in `pc/robot/` for
  the server. Run them after every change.
- **Linters:** `tools/lint.sh`: cppcheck on the C (`brew install cppcheck`), ESLint
  and tsc on `pc/robot` (`npm run lint`, `npm run typecheck`). Kept clean.
- **The page without the robot:** in `pc/robot/`, start a test server with a
  database and pictures of its own, which the robot doesn't find:
  `RECORDINGS=/tmp/robocar-test ROBOT_PORT=4311 PORT=8091 ANNOUNCE_TO=127.0.0.1 npm start`;
  then, in another terminal, replay a stored boot to it: `ROBOT_PORT=4311 npm run
  fakerobot -- <boot id>` (`robot status` gives a boot's id; `--speed=10` replays
  10 times faster, `--no-replay` only answers commands). Open http://127.0.0.1:8091/,
  or `ROBOT_API=http://127.0.0.1:8091 ./robot …`. The fake robot reads the boot from
  `recordings/robot2.duckdb` (`ROBOT_DB` for another), sends its moves, frames,
  statuses and snapshots as they came, then answers every command, each as a move,
  driving its pose at the robot's speeds; `snap` sends the boot's snapshots one
  after another.
- **Old drives** (before 7 Nov: the recordings, takes, the 3D viewer): the new code
  never opens `recordings/robot.duckdb`. Look at them with the code of then:
  `git checkout data-v1`, `npm ci && npm start` in `pc/robot/` (it opens the old
  file), then `git checkout main` (and `npm ci`) to come back. No converter.

### The map (`robot map`)

`robot map [n]` gives the PC's map at snapshot n as JSON: the 6 × 6 m window round
the robot, 10 cm cells in three layers (G the floor, L1 3-13 cm, L2 13-23 cm) as cell
bytes, and the whole-house tiles; its `format` says how to read them. `robot map
--png` draws it as a picture (the robot and its path where the PC's walls corrected
them to); `--lines` adds the outline maps; `--robot` asks the robot for its own window
now. `robot map --help` says the colours.

Standing still, the floor is seen in rings at each zone row's distance (computed for
the ToF at 9 cm: ~25-33, 33-48, 48-95 cm from the centre, row 5 beyond); driving
fills the rest. A flat face often fills two cells: the map marks where the face was
seen, not how thick the object is.
## Build and flash

Build with the Pico VS Code extension (SDK/toolchain in `~/.pico-sdk/`, CMake/Ninja
from Homebrew) or from a terminal (`PICO_SDK_PATH` etc. are set in `~/.zshrc`):
```sh
cmake -S . -B build -G Ninja   # first time or after deleting build/
# if build/CMakeCache.txt still says PICO_BOARD pico2: add -DPICO_BOARD=pico2_w once
cmake --build build
```
If the extension downloads its own CMake/Ninja again, point `.vscode/settings.json` back
at Homebrew's (one copy of each tool). `PICO_BOARD` is `pico2_w` for every
firmware (PicoA's WiFi); PicoB's firmware runs the same on its plain Pico 2.
Robot firmware: `build/picoA/picoA_app.uf2` onto **PicoA**, `build/picoB/picoB_app.uf2`
onto **PicoB**. Bring-up: `picoA_bringup.uf2` / `picoB_bringup.uf2`. In VS Code, Run /
Flash / Debug ask which firmware to use (`picoA/picoA_app`, `picoB/picoB_app`, or
the bring-up ones); they flash whichever Pico is on the USB cable, so pick the
matching one.

Starting the server and steering: "Robot firmware" above. The bring-up viewer:
[doc/BRINGUP.md](doc/BRINGUP.md).

## Docs

- **README.md** (this): how to build and run it, and how we work.
- **[doc/ARCHITECTURE.md](doc/ARCHITECTURE.md)**: how the robot works now, module by
  module, where the code is, and Daniel's decisions. Only the current state.
- **[doc/TODO.md](doc/TODO.md)**: what is left: big features and ideas, and small
  fixes to existing modules.
- **[doc/CHANGELOG.md](doc/CHANGELOG.md)**: what happened, newest first (robot runs,
  results, what was tried and dropped, review findings). Only history.
- **[doc/ROBOT_TESTS.md](doc/ROBOT_TESTS.md)**: the tests with the real robot, step by step.
- **[doc/GUARD.md](doc/GUARD.md)**: `robot guard`: the decisions, how to use it, and what is left (the
  Christmas run).
- **[doc/MEASUREMENTS.md](doc/MEASUREMENTS.md)**: what was measured on the robot; memory and stack.
- **[doc/MOTOR_FAULT.md](doc/MOTOR_FAULT.md)**: the right wheels' fault of 24 Dec: the data, the possible
  causes, what to test next (open).
- **[doc/BRINGUP.md](doc/BRINGUP.md)**: testing the PCB: the bring-up firmware and viewer, the
  motors' and encoders' wiring.
- **[doc/REFERENCES.md](doc/REFERENCES.md)**: the data sheets and example projects used.
- **[doc/GLOSSARY.md](doc/GLOSSARY.md)**: the words.
- **[doc/CAMERA_PARAMS.md](doc/CAMERA_PARAMS.md)**, **[doc/TOF_PARAMS.md](doc/TOF_PARAMS.md)**:
  the camera's and the ToF's numbers as we take them, next to the data sheets'.
- **[doc/OBJECTS_PLAN.md](doc/OBJECTS_PLAN.md)**: objects on the map from the camera
  (in progress); background in [doc/inspiration/](doc/inspiration/).
- **[doc/DATA_FLOW_PLAN.md](doc/DATA_FLOW_PLAN.md)**: the data-flow rework (what the
  robot sends, how, the maps), steps 1-9; **[doc/OUTLINE_MAP_PLAN.md](doc/OUTLINE_MAP_PLAN.md)**:
  the PC's outline maps, walls and pose correction, and what is next for them (a
  fresh session starts at its "For the fresh session");
  **[doc/CLI_API_PLAN.md](doc/CLI_API_PLAN.md)**: the command API and the `robot` CLI.
- **[architecture-diagram/](architecture-diagram/)**: the modules and data flows as a
  page (`npm run dev` there), checked against the code (`npm run resolve`).
- **[AGENTS.md](AGENTS.md)**: how AI agents answer (short, bullets, plain words).
- **[doc/archive/](doc/archive/)**: the old plans and reviews, unchanged. TODO.md
  links into them where they hold a design not built yet.

## How we work

- **Visible progress first.** Each step should change something the robot does;
  groundwork (timing, telemetry) only when a feature needs it.
- **Ask before changing behaviour that wasn't agreed.** An idea in TODO.md needs
  Daniel's yes before it is built.
- **A step:** read the code it changes (and the archived plan part, if there is
  one); host tests first where they make sense; `./run_tests.sh` and
  `tools/lint.sh` stay green; build.
- **Truth comes from the sensors** (Daniel, 12 Dec). Where a robot test needs to know
  where the robot truly is, a hard reading (the ToF seeing the same wall before and
  after) beats a hand measurement, which is a rough check only. Each run differs a little
  (battery, dust on the floor, worn wheels): errors of 1-2 % are not worth fixing on a
  few runs; only big, sure ones.
- **Robot tests only when a step changes what the robot does** or needs the
  robot's numbers. A pure refactor is checked by the host tests (same output before
  and after) and rides along with the next robot test. Hand Daniel the steps in the
  style of [doc/ROBOT_TESTS.md](doc/ROBOT_TESTS.md) and wait for the log.
- **After a step:** update ARCHITECTURE.md (what changed), TODO.md (what is done or
  new), README (how to use it), ROBOT_TESTS.md (its robot test), and the CHANGELOG (what happened, including
  any red flags found in a review pass).
- **Say which Picos to flash** at the end of every step: PicoA, PicoB, both or
  none, with the file (`build/picoA/picoA_app.uf2`, `build/picoB/picoB_app.uf2`)
  and why (e.g. the link version went up: both).
- **Commit only when Daniel asks.**

## Conventions

- **VL53 rows and columns are numbered 1-8** everywhere people read them: the docs,
  the robot's console (`zone row 5 col 3`), the database (`row`, `col`). Row 1 is
  the top row, row 8 the bottom; column 1 is on the left as the robot sees it.
  Rows 1-4 look up, rows 5-8 down (row r's centre is (r − 4.5) × 5.625° below
  level); rows 7-8 see the floor close by, row 6 further out, row 5 meets it only
  beyond ~90 cm (the ToF at 9 cm; ~65 cm before the PCB was lifted). Only array indexes in the code start at 0 (`row index 4` is row
  5); comments that name a row say "index" when they mean one. The sensor's own
  zone numbers (0-63, `zone` in the database) are not rows.

## Git conventions

- Commit to the `main` branch, always: no feature branches.
- Do not add Claude (or any AI assistant) as a co-author: no `Co-Authored-By:`
  trailer in commit messages.
