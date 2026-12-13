# The vision-model lab

Small scripts for trying the local vision model (Gemma 4 on llama.cpp) on stored snapshots,
outside the server. Made for [doc/OBJECT_PLACING_PLAN.md](../../../doc/OBJECT_PLACING_PLAN.md);
the CHANGELOG (13 Dec, "research log") says what they showed. Not part of the server: nothing here is imported
by `src/`, and it isn't type-checked or linted with it.

## Set-up

- **A test server on a copy of the database** (README, "The page without the robot"), so
  the robot's own server and database stay untouched. The scripts read it over HTTP:
  ```
  mkdir -p /tmp/lab-rec/camera && cp recordings/robot2.duckdb /tmp/lab-rec/
  cp -R recordings/camera/<boot's folder> /tmp/lab-rec/camera/
  RECORDINGS=/tmp/lab-rec ROBOT_PORT=4311 PORT=8091 ANNOUNCE_TO=127.0.0.1 npm start
  ```
- **The model server** (llama.cpp) on :8080.
- **Python with Pillow** for the drawing scripts in `py/`:
  `python3 -m venv /tmp/lab-venv && /tmp/lab-venv/bin/pip install -r vlm_lab/py/requirements.txt`.
- **Env**, in the shell running the scripts (from `pc/robot/`):
  - `BOOT`: the boot's id (required);
  - `RECORDINGS`: the test server's recordings folder (for the pictures);
  - `LAB_PYTHON`: the Python with Pillow (default `python3`);
  - `ROBOT_API` (default `http://127.0.0.1:8091`), `MODEL_API` (`http://127.0.0.1:8080`),
    `MODEL` (`gemma-4-31b`);
  - `LAB_OUT`: where results and pictures go (default `recordings/vlm_lab/`, not in git);
  - `EXP_THINKING=1`: thinking on (default off).
- The server's answers are cached in `LAB_OUT/cache/`. Delete it after the server's maps or
  poses change.

## The scripts

- `node vlm_lab/tokens.ts <n> [scales...]`: how many image tokens snapshot n's picture
  costs at each enlargement.
- `node vlm_lab/detect.ts <k> <n>...`: `robot detect`'s own session (same prompt, same
  checks) on pictures enlarged k times. Each box is placed by the PC's corrected pose,
  with the sizes it implies and the ToF in its direction. Adds to
  `LAB_OUT/detect_x<k>.json`. Its `cx`, `cy` are the box's front edge's middle (since
  M6, 13 Dec; files from before hold a rectangle's centre: start a new file).
- `node vlm_lab/match.ts <detect json> <n:i> <n:i,...> [expected]`: is sighting n:i (the
  i-th box of snapshot n) one of the known ones? Zoomed crops to the model; prompt in
  `prompts/match.md`.
- `node vlm_lab/fuse.ts <detect json> <n:i>...`: one place from several sightings of one
  object, and how far each ray passes from it. `RAW=1`: odometry poses; `NOTOF=1`: camera
  distances only. The pass distances show agreement, not accuracy.
- `node vlm_lab/views.ts <x> <y> [range]`: the snapshots whose camera saw a map point,
  with nothing blocked in between.
- `node vlm_lab/free.ts <n>`: how much of each object's rectangle at snapshot n is free
  floor, blocked or unknown by the PC's cell map (solid things should be mostly blocked).
- `node vlm_lab/map.ts <n> [map snapshot] [rectangles]`: the cell map around snapshot n's
  robot, drawn for a model.
- `py/`: `render_map.py` (that map picture), `overlay.py` (boxes on a picture, enlarged
  or as a zoomed crop), `enlarge.py`, `sheet.py` (a contact sheet of a boot's pictures:
  `sheet.py <camera folder> <out.png> <first> <last>`).

## Picture size

- llama.cpp fits a Gemma 4 picture to a token budget: 16 px patches pooled 3 × 3, so one
  token per 48 × 48 px. A small picture is only enlarged to the minimum.
- Measured: 160 × 120: 80 image tokens; 640 × 480: 130; 768 × 576: 192 (an exact 48 px
  grid, passed through unchanged); 960 × 720: 300.
- Send 4.8× (768 × 576), nearest neighbour, overlays drawn after enlarging. Detection
  was better than on the raw picture (CHANGELOG, 13 Dec).

## Rules

- **Never against the robot's own server or database:** a test server on a copy.
- **Results stay out of git** (`recordings/`).
