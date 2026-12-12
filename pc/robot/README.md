# The robot server (`pc/robot`)

The PC side of RoboCar. PicoA connects to it over WiFi. It stores everything the robot
sends (moves, ToF frames, snapshots with camera pictures) in a DuckDB database. It
builds the PC's maps (the cell map and the outline map with the drift correction) and
serves the page that shows and steers the robot. The `robot` command line talks to the
same server. How it works: [../../doc/ARCHITECTURE.md](../../doc/ARCHITECTURE.md), the PC.

## Run the server

Needs Node.js 24 or newer. In this folder:

```sh
npm ci        # first time, or after package.json changed
npm start     # the server; stop it with Ctrl-C
```

- The page: **http://127.0.0.1:8081/**
- The robot finds the server by itself (the server announces itself on the network).
  Switch the robot on after the server is running, or wait a few seconds.
- The log is shown in the terminal and the page, and written to `logs/`.
- What is stored goes to `recordings/` (the database `robot2.duckdb`, the pictures in
  `camera/`).

## The `robot` command line

In a second terminal, in this folder, with the server running:

```sh
./robot --help          # every command
./robot status          # is the robot connected
./robot steer r30       # turn 30° left; d50: drive 50 cm; g100,0: go to a point
./robot snap            # a snapshot: picture, ToF frame, pose
./robot map --png       # the PC's map as a picture (the file's path comes back)
```

## Other commands

| Command | Does |
|---|---|
| `npm test` | the host tests (about a minute) |
| `npm run lint`, `npm run typecheck` | ESLint, tsc |
| `npm run sim -- <scenario>` | the map simulator; without a scenario it lists them |
| `npm run score` | scores the pose correction on the stored drives and the simulator |
| `npm run fakerobot -- <boot id>` | replays a stored boot as if the robot sent it |

## Settings

From the environment or a `.env` file (see `src/main.ts`): `PORT` (the page, 8081),
`ROBOT_PORT` (4211), `RECORDINGS` (default `recordings/`), `ROBOT_DB` (default
`recordings/robot2.duckdb`), `MODEL_API` and `MODEL` (the vision model for `robot
detect`), `ANNOUNCE_TO`.

**A test server beside the real one** (its own database and ports, not found by the
robot):

```sh
RECORDINGS=/tmp/robocar-test ROBOT_PORT=4311 PORT=8091 ANNOUNCE_TO=127.0.0.1 npm start
```

Only one program may hold the database at a time: to read it while the server runs,
copy it first.
