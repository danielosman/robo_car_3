// The robot's viewer and steering page (doc/ARCHITECTURE.md, the PC): the map as the robot
// had it at any snapshot (its window over the whole-house map's tiles, the path it
// drove), where it was and what it saw then (camera with features, ToF, colour, pose),
// the log, and steering: buttons, boxes for drive, rotate and watch, and a click on
// the live map sends the robot there. Every steering command goes to the command API
// (POST /api/robot/<command>, doc/CLI_API_PLAN.md), into the queue the CLI's go into;
// the answers come back in the log, which shows everyone's.
// The objects robot detect found (doc/OBJECT_PLACING_PLAN.md): the shown snapshot's boxes
// on the camera picture; on the map one rectangle per object, worked out by the server
// from the boot's boxes up to the snapshot shown (objects/link.ts), each box placed by its
// own snapshot's correction, so drawn as it comes; those seen in this snapshot brighter.
// The PC's outline map (doc/OUTLINE_MAP_PLAN.md) over the cell map or alone, a colour a
// band. The robot, its path, the snapshots, the ToF readings and the objects are drawn where the PC's
// walls corrected them to (the correction of the snapshot shown; the server sends the live
// pose as raw odometry; the objects come placed); a click to steer goes as the map's place: the server turns it
// into the robot's frame (api/corrections.ts).
// Map frame: x forward at power-up, y left; drawn with x up and y to the left, as
// the robot's `m` prints it.

const $ = id => document.getElementById(id);
const CELL = 0.1, TILE = 20;
const COLORS = { 1: "--blocked", 2: "--overhang", 3: "--nofloor", 4: "--drivable", 5: "--open" };
const css = name => getComputedStyle(document.documentElement).getPropertyValue(name).trim();
const columnColor = Object.fromEntries(Object.entries(COLORS).map(([k, v]) => [k, css(v)]));
// The moves with a box for their number (robot steer --help), then the other buttons
// and the command each sends.
const MOVES = [["d", "drive", "cm", "50"], ["r", "rotate", "°", "30"], ["w", "watch", "s", "60"]];
const ACTIONS = [["snap", "snap"], ["clear map", "clear_map"]];
const WEAK = 2; // of 15: columns set less confidently count as unknown when "hide weak" is ticked (~10 %, as replay)
const FOOT = { front: 0.095, back: -0.095, half: 0.1175 }; // the robot's footprint, m
// The camera of the boot shown (its own copy of the mounting, /api/mounting?boot=):
// where it sits on the robot (m), half its view across; null until loaded.
let CAM = null;
const LABEL_COLORS = { chair: "#ff9f43", table: "#feca57", sofa: "#54a0ff", door: "#c8d6e5", doorway: "#ffffff", plant: "#1dd1a1",
                       shelf: "#ff6b6b", cabinet: "#f368e0", box: "#48dbfb", person: "#ee5253",
                       animal: "#c8a27a", object: "#a29bfe" };

// --- state ---
let ws = null, robotStatus = { state: "waiting" }, livePose = null, poseFresh = 0, goal = null;
let boots = [], boot = null, snapshots = [], index = -1, detail = null, mapView = null, objects = null, outline = null;
let image = null;
let building = false;  // the snapshot shown has come, its outline and cell map not yet
// ?snapshot=<n>: open that snapshot of the newest boot, once (e.g. after robot detect n).
let askedSnapshot = Number(new URL(location.href).searchParams.get("snapshot")) || null;
const view = { cx: 0, cy: 0, scale: 80 }; // the map's centre (m) and pixels per metre
let follow = true;

// --- the map ---
const canvas = $("map"), ctx = canvas.getContext("2d");
function resize() {
  const r = canvas.getBoundingClientRect(), dpr = window.devicePixelRatio || 1;
  canvas.width = Math.round(r.width * dpr);
  canvas.height = Math.round(r.height * dpr);
  draw();
}
const toScreen = (x, y) => {
  const dpr = window.devicePixelRatio || 1;
  return [canvas.width / 2 - (y - view.cy) * view.scale * dpr, canvas.height / 2 - (x - view.cx) * view.scale * dpr];
};
const toWorld = (px, py) => { // CSS pixels in the canvas
  const r = canvas.getBoundingClientRect();
  return [view.cx - (py - r.height / 2) / view.scale, view.cy - (px - r.width / 2) / view.scale];
};

function cellRect(cx, cy) { // world cell -> screen rect (x, y, w, h)
  const [ax, ay] = toScreen((cx + 1) * CELL, (cy + 1) * CELL), [bx, by] = toScreen(cx * CELL, cy * CELL);
  return [Math.min(ax, bx), Math.min(ay, by), Math.abs(bx - ax) + 0.5, Math.abs(by - ay) + 0.5];
}

function drawRobot(x, y, yaw, color, alpha = 1) {
  const c = Math.cos(yaw), s = Math.sin(yaw);
  const corner = (f, l) => toScreen(x + c * f - s * l, y + s * f + c * l);
  ctx.globalAlpha = alpha;
  ctx.beginPath();
  for (const [f, l] of [[FOOT.front, FOOT.half], [FOOT.front, -FOOT.half], [FOOT.back, -FOOT.half], [FOOT.back, FOOT.half]]) {
    const [px, py] = corner(f, l);
    ctx.lineTo(px, py);
  }
  ctx.closePath();
  ctx.fillStyle = color + "55";
  ctx.fill();
  ctx.lineWidth = 2;
  ctx.strokeStyle = color;
  ctx.stroke();
  const [hx, hy] = corner(FOOT.front + 0.08, 0), [ox, oy] = corner(0, 0);
  ctx.beginPath(); ctx.moveTo(ox, oy); ctx.lineTo(hx, hy); ctx.stroke();
  ctx.globalAlpha = 1;
}

// Odometry's pose to the corrected one, by the correction of the snapshot shown (none until it has
// loaded), or by c. As correction.ts corrected(): keep the two the same.
function corrected(p, c = outline?.correction ?? { x: 0, y: 0, yaw: 0 }) {
  const cos = Math.cos(c.yaw), sin = Math.sin(c.yaw), x = Number(p.x), y = Number(p.y);
  return { x: cos * x - sin * y + c.x, y: sin * x + cos * y + c.y, yaw: Number(p.yaw ?? 0) + c.yaw };
}
// Where the snapshots up to the one shown were taken: corrected; odometry's without an outline map.
const snapshotPlaces = () => outline?.snapshots ?? snapshots.slice(0, index + 1).filter(s => s.x !== null);
// The outline map's bands, L1 (what blocks the robot) drawn last, on top.
const BAND_ORDER = ["above", "L2", "L1"];
const bandShown = band => document.querySelector(`#bands input[data-band="${band}"]`).checked;

function drawOutline() {
  if (!$("showoutline").checked || !outline) return;
  const dpr = window.devicePixelRatio || 1;
  ctx.lineWidth = 2 * dpr;
  ctx.lineCap = "round";
  for (const band of BAND_ORDER) {
    if (!bandShown(band)) continue;
    for (const [ax, ay, bx, by, color] of outline.bands.find(b => b.band === band)?.strokes ?? []) {
      ctx.strokeStyle = color;
      ctx.beginPath(); ctx.moveTo(...toScreen(ax, ay)); ctx.lineTo(...toScreen(bx, by)); ctx.stroke();
    }
  }
  ctx.lineCap = "butt";
}

function draw() {
  const W = canvas.width, H = canvas.height, dpr = window.devicePixelRatio || 1;
  ctx.fillStyle = css("--unknown");
  ctx.fillRect(0, 0, W, H);
  // A metre grid, the origin (power-up point).
  ctx.strokeStyle = "#222";
  ctx.lineWidth = 1;
  const [x0, y0] = toWorld(canvas.clientWidth, canvas.clientHeight), [x1, y1] = toWorld(0, 0);
  for (let x = Math.floor(Math.min(x0, x1)); x <= Math.max(x0, x1); x++) { const [, py] = toScreen(x, 0); ctx.beginPath(); ctx.moveTo(0, py); ctx.lineTo(W, py); ctx.stroke(); }
  for (let y = Math.floor(Math.min(y0, y1)); y <= Math.max(y0, y1); y++) { const [px] = toScreen(0, y); ctx.beginPath(); ctx.moveTo(px, 0); ctx.lineTo(px, H); ctx.stroke(); }

  if (mapView && $("showcells").checked) {
    const w = mapView.window;
    const inWindow = (cx, cy) => w && cx >= w.originX && cx < w.originX + w.cellsX && cy >= w.originY && cy < w.originY + w.cellsY;
    const hide = $("hideweak").checked;
    const known = i => w.columns[i] && !(hide && w.confidence[i] < WEAK);
    // The whole-house map's columns: full where the window doesn't reach, dimmed under
    // the window where it doesn't know the column now.
    for (const t of mapView.tiles) {
      for (let ix = 0; ix < TILE; ix++) for (let iy = 0; iy < TILE; iy++) {
        const c = t.columns[ix * TILE + iy];
        if (!c) continue;
        const cx = t.tx * TILE - TILE / 2 + ix, cy = t.ty * TILE - TILE / 2 + iy;
        let alpha = 1;
        if (inWindow(cx, cy)) {
          if (known((cx - w.originX) * w.cellsY + (cy - w.originY))) continue;
          alpha = 0.35;
        }
        ctx.globalAlpha = alpha;
        ctx.fillStyle = columnColor[c];
        ctx.fillRect(...cellRect(cx, cy));
      }
    }
    ctx.globalAlpha = 1;
    if (w) {
      for (let ix = 0; ix < w.cellsX; ix++) for (let iy = 0; iy < w.cellsY; iy++) {
        const c = w.columns[ix * w.cellsY + iy];
        if (!known(ix * w.cellsY + iy)) continue;
        ctx.globalAlpha = 0.45 + 0.55 * Math.min(1, w.confidence[ix * w.cellsY + iy] / 8);
        ctx.fillStyle = columnColor[c];
        ctx.fillRect(...cellRect(w.originX + ix, w.originY + iy));
      }
      ctx.globalAlpha = 1;
      const [ax, ay] = toScreen((w.originX + w.cellsX) * CELL, (w.originY + w.cellsY) * CELL), [bx, by] = toScreen(w.originX * CELL, w.originY * CELL);
      ctx.setLineDash([6 * dpr, 5 * dpr]);
      ctx.strokeStyle = "#556";
      ctx.strokeRect(Math.min(ax, bx), Math.min(ay, by), Math.abs(bx - ax), Math.abs(by - ay));
      ctx.setLineDash([]);
    }
  }
  drawOutline();
  const [ox, oy] = toScreen(0, 0);
  ctx.strokeStyle = "#666";
  ctx.beginPath(); ctx.arc(ox, oy, 4 * dpr, 0, 2 * Math.PI); ctx.stroke();

  // The path driven up to the snapshot shown, and where each snapshot was taken (a click
  // on one shows it).
  ctx.strokeStyle = "#7aa7d988";
  ctx.lineWidth = 1.5 * dpr;
  ctx.beginPath();
  for (const p of outline?.path ?? mapView?.path ?? []) { const [px, py] = toScreen(p.x, p.y); ctx.lineTo(px, py); }
  ctx.stroke();
  for (const s of snapshotPlaces()) {
    const [px, py] = toScreen(s.x, s.y);
    ctx.fillStyle = "#7aa7d9";
    ctx.beginPath(); ctx.arc(px, py, 2.5 * dpr, 0, 2 * Math.PI); ctx.fill();
  }

  // The ToF frame of the snapshot: its valid zones (sure and less sure), by height.
  if (detail) {
    for (const t of detail.zones) {
      if (t.x === null || !["sure", "less_sure"].includes(t.kind)) continue;
      const z = Number(t.z), at = corrected(t), [px, py] = toScreen(at.x, at.y);
      ctx.fillStyle = z < 0.03 ? "#6c6" : z < 0.13 ? "#f55" : z < 0.23 ? "#fa4" : "#aaf";
      ctx.fillRect(px - 1.5 * dpr, py - 1.5 * dpr, 3 * dpr, 3 * dpr);
    }
    const s = detail.snapshot;
    if (s.x !== null) { const p = corrected(s); drawRobot(p.x, p.y, p.yaw, "#7aa7d9", showingLive() ? 0.5 : 1); }
  }
  drawObjects();
  if (livePose && showingLive()) { const p = corrected(livePose); drawRobot(p.x, p.y, p.yaw, "#5fe08a"); }
  if (goal) {
    const [gx, gy] = toScreen(goal.x, goal.y);
    ctx.strokeStyle = "#ffd75e";
    ctx.lineWidth = 2 * dpr;
    ctx.beginPath(); ctx.arc(gx, gy, 9 * dpr, 0, 2 * Math.PI); ctx.moveTo(gx - 14 * dpr, gy); ctx.lineTo(gx + 14 * dpr, gy);
    ctx.moveTo(gx, gy - 14 * dpr); ctx.lineTo(gx, gy + 14 * dpr); ctx.stroke();
  }
}

// An object's rectangle in the map frame (objects/link.ts): its four corners.
function objectCorners(o) {
  const ex = Math.cos(o.angle) * o.width / 2, ey = Math.sin(o.angle) * o.width / 2;
  const nx = Math.sin(o.angle) * o.depth / 2, ny = -Math.cos(o.angle) * o.depth / 2;
  return [[o.cx - ex - nx, o.cy - ey - ny], [o.cx + ex - nx, o.cy + ey - ny], [o.cx + ex + nx, o.cy + ey + ny], [o.cx - ex + nx, o.cy - ey + ny]];
}

// The camera's view from the snapshot shown (3 m), and the objects up to it.
function drawObjects() {
  if (!$("showobjects").checked) return;
  const dpr = window.devicePixelRatio || 1, s = detail?.snapshot;
  if (s && s.x !== null && s.image && CAM) {
    const p = corrected(s), c = Math.cos(p.yaw), sn = Math.sin(p.yaw);
    const cam = [p.x + c * CAM.x - sn * CAM.y, p.y + sn * CAM.x + c * CAM.y];
    const ray = a => [cam[0] + CAM.viewM * Math.cos(p.yaw + a), cam[1] + CAM.viewM * Math.sin(p.yaw + a)];
    ctx.setLineDash([3 * dpr, 4 * dpr]);
    ctx.strokeStyle = "#ffffff55";
    ctx.lineWidth = dpr;
    ctx.beginPath();
    for (const p of [ray(CAM.halfFov), cam, ray(-CAM.halfFov)]) ctx.lineTo(...toScreen(p[0], p[1]));
    ctx.stroke();
    ctx.setLineDash([]);
  }
  // One rectangle per object, in the corrected map frame already (objects/db.ts): drawn as
  // it comes. Seen in the snapshot shown: solid, with its label; maybe (seen from one side
  // only): dashed. Unconfirmed (mostly free floor to the ToF, objects/link.ts): not filled,
  // "?" under it. Missed from 2 or more stands: "missed 3×" under it.
  for (const o of objects?.map ?? []) {
    const pts = objectCorners(o);
    const here = o.sightings.some(v => v.sequence === Number(s?.sequence)), color = LABEL_COLORS[o.label] ?? "#fff";
    ctx.globalAlpha = here ? 1 : 0.55;
    ctx.strokeStyle = color;
    ctx.lineWidth = 2 * dpr;
    ctx.setLineDash(o.sure ? [] : [5 * dpr, 4 * dpr]);
    ctx.beginPath();
    for (const [x, y] of pts) ctx.lineTo(...toScreen(x, y));
    ctx.closePath(); ctx.fillStyle = color + "33"; if (!o.unconfirmed) ctx.fill();
    ctx.stroke();
    ctx.setLineDash([]);
    const [px, py] = toScreen(o.cx, o.cy);
    ctx.fillStyle = color;
    ctx.font = `${11 * dpr}px system-ui, sans-serif`;
    ctx.textAlign = "center";
    if (here) ctx.fillText(o.label, px, py - 4 * dpr);
    const notes = [o.unconfirmed && "?", o.missed >= 2 && `missed ${o.missed}×`].filter(Boolean);
    if (notes.length) ctx.fillText(notes.join(" "), px, py + 10 * dpr);
    ctx.textAlign = "start";
    ctx.globalAlpha = 1;
  }
}

// No mouse panning, so a click is only ever a click: it steers or picks a snapshot. The arrow
// keys pan (below), the wheel zooms. The right button is the browser's own (its context menu).
// The map's corner: where the pointer is, and while the snapshot's map is on its way, that.
let pointer = null;
function showHud() {
  const at = pointer ? `x ${(pointer[0] * 100).toFixed(0)} cm, y ${(pointer[1] * 100).toFixed(0)} cm` + (canSteer() ? "  ·  click: go there" : "") + "  ·  arrows: pan" : "";
  $("maphud").textContent = [building ? "building the map…" : "", at].filter(Boolean).join("  ·  ");
}
canvas.addEventListener("pointermove", e => {
  const r = canvas.getBoundingClientRect();
  pointer = toWorld(e.clientX - r.left, e.clientY - r.top);
  showHud();
});
// A press, a move and a release is a click too: it mustn't steer.
let pressedAt = null;
canvas.addEventListener("pointerdown", e => { pressedAt = { x: e.clientX, y: e.clientY }; });
canvas.addEventListener("click", e => {
  if (pressedAt && Math.hypot(e.clientX - pressedAt.x, e.clientY - pressedAt.y) > 4) return;
  const r = canvas.getBoundingClientRect(), [wx, wy] = toWorld(e.clientX - r.left, e.clientY - r.top);
  clicked(wx, wy);
});
// The arrow keys pan one map cell (10 cm) per press, in the map's frame (+x up, +y left).
const PAN = { ArrowUp: [1, 0], ArrowDown: [-1, 0], ArrowLeft: [0, 1], ArrowRight: [0, -1] };
function pan(key) {
  view.cx += PAN[key][0] * CELL;
  view.cy += PAN[key][1] * CELL;
  follow = false;
  draw();
}
canvas.addEventListener("wheel", e => {
  e.preventDefault();
  const r = canvas.getBoundingClientRect(), before = toWorld(e.clientX - r.left, e.clientY - r.top);
  view.scale = Math.min(800, Math.max(15, view.scale * Math.exp(-e.deltaY * 0.0015)));
  const after = toWorld(e.clientX - r.left, e.clientY - r.top);
  view.cx += before[0] - after[0];
  view.cy += before[1] - after[1];
  draw();
}, { passive: false });
$("hideweak").onchange = () => draw();
for (const id of ["showcells", "showoutline"]) $(id).onchange = () => draw();
for (const box of document.querySelectorAll("#bands input")) box.onchange = () => draw();
$("zoomin").onclick = () => { view.scale = Math.min(800, view.scale * 1.4); draw(); };
$("zoomout").onclick = () => { view.scale = Math.max(15, view.scale / 1.4); draw(); };
$("center").onclick = () => { follow = true; centre(); draw(); };
function centre() {
  const p = showingLive() && livePose ? livePose : detail?.snapshot;
  if (p && p.x !== null && p.x !== undefined) { const at = corrected(p); view.cx = at.x; view.cy = at.y; }
}

// Live: the newest snapshot of the newest boot (boots come newest first).
const showingLive = () => boot === boots[0]?.boot_id && index === snapshots.length - 1;
const canSteer = () => robotStatus.state === "connected" && showingLive();

function toast(text) {
  const t = $("toast");
  t.textContent = text;
  t.style.opacity = 1;
  clearTimeout(toast.timer);
  toast.timer = setTimeout(() => { t.style.opacity = 0; }, 2500);
}

function clicked(x, y) {
  if (canSteer()) {
    // The place clicked, on the map (the server turns it into the robot's frame). Without the
    // outline map (still loading) the map is drawn by odometry: the place would be off.
    if (building || (!outline && snapshots.length)) { toast("The outline map isn't loaded yet: no goal by click"); return; }
    const cx = Math.round(x * 100), cy = Math.round(y * 100);
    // More than 3 m from the robot: refused, the answer's why (in the log) says how far.
    goal = { x, y, command: `steer g${cx},${cy}` };
    send("steer", `g${cx},${cy}`);
    draw();
    return;
  }
  // Not steering: pick the nearest snapshot within 15 px.
  let best = -1, bestD = 15 / view.scale;
  for (const s of snapshotPlaces()) {
    const d = Math.hypot(s.x - x, s.y - y), i = snapshots.findIndex(t => t.sequence === s.sequence);
    if (d < bestD && i >= 0) { bestD = d; best = i; }
  }
  if (best >= 0) { select(best); return; }
  if (robotStatus.state !== "connected") toast("The robot isn't connected");
  else toast("Showing an old snapshot: go to the newest (▶) to steer");
}

// --- the side panels ---
function showSnapshot() {
  const s = detail?.snapshot;
  if (!s) return;
  // One line on top; the rest (the boot, named by its date, is in the Boot dropdown) at the bottom.
  $("snapshotNumber").textContent = `Snapshot #${s.sequence}`;
  // The camera picture, twice its size, and the features on it.
  const cam = $("camera"), c = cam.getContext("2d");
  c.imageSmoothingEnabled = false;
  c.fillStyle = "#000";
  c.fillRect(0, 0, cam.width, cam.height);
  const nf = (detail.features ?? []).filter(f => !(f.flags & 4)).length;
  $("caminfo").textContent = s.image ? `frame ${s.camera_frame_no}, ${Number(s.exposure_ms).toFixed(0)} ms × ${Number(s.gain).toFixed(1)}, ${nf} features` : "no picture";
  if (s.image) {
    const img = new Image();
    image = img;
    img.onload = () => {
      if (image !== img) return;
      c.drawImage(img, 0, 0, cam.width, cam.height);
      drawFeatures(c, cam.width / img.width);
      drawBoxes(c, cam.width, cam.height);
    };
    img.src = `/camera/${s.boot_id}/${s.sequence}.png`;
  }
  // The ToF grid as the robot sees it.
  const rows = [];
  for (const row of detail.grid) {
    const cells = row.map(z => {
      if (!z) return `<td class="none">--</td>`;
      if (z.kind === "unsure") return `<td class="unsure" title="unsure: the distance tells nothing">?</td>`;
      const hue = Math.max(0, Math.min(240, z.mm / 3000 * 240)), cm = z.beyond ? ">254" : Math.round(z.mm / 10);
      return `<td style="background:hsl(${hue} 70% 32%)" title="${z.beyond ? "beyond 2.54 m" : `${z.mm} mm`}, ${z.kind.replace("_", " ")}">${cm}${z.kind === "less_sure" ? "~" : ""}</td>`;
    });
    rows.push(`<tr>${cells.join("")}</tr>`);
  }
  $("tof").innerHTML = rows.join("");
  // The colour reading.
  const kv = (pairs) => pairs.map(([k, v]) => `<span>${k}</span><span>${v}</span>`).join("");
  if (s.lux !== null && s.lux !== undefined) {
    $("color").innerHTML = kv([["lux", Number(s.lux).toFixed(1)], ["CIE x, y", `${Number(s.cie_x).toFixed(3)}, ${Number(s.cie_y).toFixed(3)}`]]);
    $("swatch").style.background = swatch(Number(s.color_x), Number(s.color_y), Number(s.color_z));
  } else {
    $("color").innerHTML = kv([["", s.color_x === undefined ? "no reading" : "no valid reading"]]);
    $("swatch").style.background = "transparent";
  }
  const deg = r => (Number(r) * 180 / Math.PI).toFixed(1);
  $("pose").innerHTML = s.x === null ? kv([["", "PicoB not connected"]]) : kv([
    ["x, y", `${(s.x * 100).toFixed(1)}, ${(s.y * 100).toFixed(1)} cm`], ["yaw", `${deg(s.yaw)}°`],
    ["pitch, roll", `${deg(s.pitch)}°, ${deg(s.roll)}°`], ["", `${s.stationary ? "still" : "moving"}, motors ${s.motors_on ? "on" : "off"}`],
  ]);
  const ended = s.action ? `${s.action} ${s.end_reason === "done" ? "done" : `ended: ${s.end_reason}`}` : "";
  $("snapshotInfo").innerHTML = kv([
    ["why", s.why], ["last action", ended || "none"], ["mode", s.mode], ["running", s.running || "nothing"], ["arrived", s.arrived],
  ]);
}

// The model's boxes ([ymin, xmin, ymax, xmax] on 0-1000) with their labels and the width
// they imply; the bottom edge, which places the object, thicker; dashed when it wasn't
// placed on the floor; grey when that width can't be its label's (size, objects/place.ts).
function drawBoxes(c, w, h) {
  const here = objects?.here ?? [], run = objects?.run;
  $("objinfo").textContent = objects === null ? "objects: working them out…" : !run ? `no objects: robot detect ${detail?.snapshot?.sequence ?? ""}`
    : run.result !== "ok" ? `detect failed: ${run.why}`
    : run.seconds === null ? `${here.length} objects · by ${run.model} · ${run.ran_at}`  // detect_save from outside
    : `${here.length} objects · ${run.model}${run.thinking ? "" : " (no thinking)"} · ${run.seconds} s · ${run.ran_at}`;
  if (!$("showobjects").checked) return;
  c.font = "11px system-ui, sans-serif";
  for (const o of here) {
    const [ymin, xmin, ymax, xmax] = o.bbox;  // y first on 0-1000 (objects/labels.ts)
    const x = xmin / 1000 * w, y = ymin / 1000 * h, bw = (xmax - xmin) / 1000 * w, bh = (ymax - ymin) / 1000 * h;
    const color = o.size === "too_small" || o.size === "too_big" ? "#999" : LABEL_COLORS[o.label] ?? "#fff";
    c.strokeStyle = color;
    c.setLineDash(o.floor === "floor" ? [] : [4, 3]);
    c.lineWidth = 1;
    c.strokeRect(x + 0.5, y + 0.5, bw, bh);
    c.lineWidth = 2.5;
    c.beginPath(); c.moveTo(x, y + bh); c.lineTo(x + bw, y + bh); c.stroke();
    c.setLineDash([]);
    const text = `${o.label}${o.width !== null ? ` ${Math.round(o.width * 100)} cm wide` : ""}${o.confidence !== null ? ` ${o.confidence}%` : ""}${o.distance !== null ? ` ${Math.round(o.distance * 100)} cm` : ""}${o.floor === "cut_off" ? " (at most)" : o.floor === "floor" ? "" : ` (${o.floor.replace("_", " ")})`}`;
    const tw = c.measureText(text).width + 6, tx = Math.max(0, Math.min(x, w - tw));  // kept inside the picture
    c.fillStyle = "#000a";
    c.fillRect(tx, Math.max(0, y - 13), tw, 13);
    c.fillStyle = color;
    c.fillText(text, tx + 3, Math.max(10, y - 3));
  }
}

function drawFeatures(c, k) {
  if (!$("showfeatures").checked || !detail?.features) return;
  for (const f of detail.features) {
    if (f.flags & 4) continue; // lost
    // New green, young yellow, older red; missed (not found in this frame) grey.
    c.strokeStyle = f.flags & 2 ? "#888" : f.age === 0 ? "#5fe08a" : f.age < 10 ? "#ffd75e" : "#ff6b5e";
    c.lineWidth = 1.5;
    c.strokeRect(f.x * k - 3, f.y * k - 3, 6, 6);
    if (f.dx || f.dy) { c.beginPath(); c.moveTo(f.x * k, f.y * k); c.lineTo((f.x - f.dx) * k, (f.y - f.dy) * k); c.stroke(); }
  }
}
$("showfeatures").onchange = () => showSnapshot();
$("showobjects").onchange = () => { showSnapshot(); draw(); };

// What robot detect saved for the snapshot shown, again (after a detect ran on it).
async function reloadObjects() {
  const s = snapshots[index];
  if (!s) return;
  objects = await getJson(`/api/snapshots/${boot}/${s.sequence}/objects`);
  showSnapshot();
  draw();
}

// XYZ (any scale) as a display colour of fixed brightness (sRGB, D65).
function swatch(X, Y, Z) {
  if (!(Y > 0)) return "transparent";
  const k = 0.5 / Y;
  const lin = [3.2406 * X - 1.5372 * Y - 0.4986 * Z, -0.9689 * X + 1.8758 * Y + 0.0415 * Z, 0.0557 * X - 0.204 * Y + 1.057 * Z].map(v => v * k);
  const max = Math.max(1, ...lin);
  const g = lin.map(v => Math.max(0, v / max)).map(v => v <= 0.0031308 ? 12.92 * v : 1.055 * v ** (1 / 2.4) - 0.055);
  return `rgb(${g.map(v => Math.round(v * 255)).join(",")})`;
}

// --- loading ---
async function getJson(url) {
  const r = await fetch(url);
  if (!r.ok) throw new Error(`${url}: ${r.status}`);
  return r.json();
}

async function loadBoots(prefer) {
  boots = await getJson("/api/boots");
  // Shown by the boot's folder name (YYYYMMDDHHMM: when it started); chosen by its boot id.
  $("boot").innerHTML = boots.map(b => `<option value="${b.boot_id}">${b.folder} · ${b.snapshots}</option>`).join("");
  const want = prefer ?? boot ?? boots[0]?.boot_id;
  if (want) { $("boot").value = want; await loadSnapshots(want); }
}
$("boot").onchange = () => loadSnapshots($("boot").value);

// The boot's snapshots for the timeline (/api/snapshots), with numbers as numbers.
async function readSnapshots(b) {
  snapshots = (await getJson(`/api/snapshots?boot=${b}`)).map(s => ({ ...s, x: s.x === null ? null : Number(s.x), y: Number(s.y), sequence: Number(s.sequence) }));
  $("timeline").max = Math.max(0, snapshots.length - 1);
}

async function loadSnapshots(b) {
  if (b !== boot) { loadMounting(b); outline = null; mapView = null; }  // another boot's correction is not this one's
  boot = b;
  await readSnapshots(b);
  const at = askedSnapshot !== null && b === boots[0]?.boot_id ? snapshots.findIndex(s => s.sequence === askedSnapshot) : -1;
  askedSnapshot = null;
  if (at >= 0) follow = true;
  await select(at >= 0 ? at : snapshots.length - 1);
}

// The snapshot shown: what it saw at once, then its map (the outline and the cell map
// together: the cells are placed by the outline's correction). The first read of a boot's
// outline after a server start replays the boot (~35 s for a long run); until it comes the
// map shows the last one, and the new snapshot's ToF dots and robot are placed by its
// correction; the objects come when the server has worked them out. An answer for a snapshot (or boot) no longer shown is dropped.
let loading = 0;
async function select(i) {
  if (!snapshots.length) return;
  index = Math.max(0, Math.min(snapshots.length - 1, i));
  $("timeline").value = index;
  const s = snapshots[index], mine = ++loading, b = boot, at = `/api/snapshots/${b}/${s.sequence}`;
  const current = () => mine === loading && b === boot;
  const map = Promise.all([getJson(`${at}/map`), getJson(`${at}/outline`).catch(err => { toast(`no outline map: ${err.message}`); return null; })])
    .finally(() => { if (current()) { building = false; showHud(); } });
  building = true;
  showHud();
  // The objects come when the server has worked them out (it needs the outline map too).
  const found = getJson(`${at}/objects`).catch(err => { toast(`no objects: ${err.message}`); return null; });
  const d = await getJson(at);
  if (!current()) return;
  detail = d;
  objects = null;
  if (follow) centre();
  showSnapshot();
  draw();
  void found.then(o => { if (current()) { objects = o; showSnapshot(); draw(); } });
  const [m, l] = await map;
  if (!current()) return;
  mapView = m;
  outline = l;  // none (an error): everything by odometry
  if (follow) centre();
  draw();
}
$("timeline").oninput = () => select(Number($("timeline").value));
$("prev").onclick = () => select(index - 1);
$("next").onclick = () => select(index + 1);

// --- the robot: status, live pose, steering, the log ---
// One command, as the CLI sends it; its answers come in the log.
async function send(command, args = "") {
  try {
    const r = await fetch(`/api/robot/${command}?from=page&nowait`, { method: "POST", body: args });
    if (!r.ok) { const a = JSON.parse(await r.text()); toast(a.why ?? a.error); }
  } catch (err) { toast(`Not sent: ${err.message}`); }
}

$("stop").onclick = () => { send("stop"); goal = null; draw(); };
$("idle").onclick = () => send("mode", "idle");
$("manual").onclick = () => send("mode", "manual");

const buttons = [$("stop"), $("idle"), $("manual")];
function button(label, onclick) {
  const b = document.createElement("button");
  b.textContent = label;
  b.onclick = onclick;
  buttons.push(b);
  $("keys").append(b);
  return b;
}
for (const [letter, what, unit, start] of MOVES) {
  // A text box, not a number box: those don't take a lone "-" everywhere.
  const box = Object.assign(document.createElement("input"), { type: "text", value: start, size: 4, title: `${what}, ${unit}` });
  box.className = "num";
  button(`${what} (${unit})`, () => {
    const v = box.value.trim();
    if (!/^-?\d+$/.test(v)) { toast(`${what}: a whole number of ${unit}, a minus allowed`); return; }
    send("steer", `${letter}${v}`);
  });
  $("keys").append(box);
}
for (const [label, command] of ACTIONS) button(label, () => send(command));
button("status", async () => {
  try { append(`${await (await fetch("/api/robot/status", { method: "POST" })).text()}`, "note"); } catch (err) { toast(err.message); }
});
const logToggle = document.createElement("button");
logToggle.textContent = "log ▾";
logToggle.onclick = () => { $("footer").classList.toggle("hidden"); logToggle.textContent = $("footer").classList.contains("hidden") ? "log ▸" : "log ▾"; resize(); };
$("keys").append(logToggle);
// Space stops, as the Stop button does; the arrow keys pan the map. Not in a box, a select or
// the timeline, which take the keys themselves; a checkbox doesn't.
document.addEventListener("keydown", e => {
  const t = e.target;
  if (e.metaKey || e.ctrlKey || e.altKey || t.tagName === "SELECT" || (t.tagName === "INPUT" && t.type !== "checkbox")) return;
  if (e.key === " ") { e.preventDefault(); $("stop").click(); return; }
  if (PAN[e.key]) { e.preventDefault(); pan(e.key); }
});

const MAX_CHARS = 512 * 1024;
let chars = 0;
function append(text, kind, command) {
  const log = $("log"), atBottom = log.scrollTop + log.clientHeight >= log.scrollHeight - 30;
  const node = kind === "text" ? document.createTextNode(text) : Object.assign(document.createElement("span"), { className: kind, textContent: text });
  log.append(node);
  chars += text.length;
  while (chars > MAX_CHARS && log.firstChild) { chars -= log.firstChild.textContent.length; log.firstChild.remove(); }
  if (atBottom) log.scrollTop = log.scrollHeight;
  // The goal's command answered (done, dropped or an error): it is gone.
  if (goal && kind === "answer" && command === goal.command) { goal = null; draw(); }
}

function showStatus() {
  const el = $("status"), s = robotStatus;
  const quiet = s.state === "connected" && s.quietSince; // the connection open, nothing arriving
  el.className = `pill ${quiet ? "quiet" : s.state === "noServer" ? "lost" : s.state}`;
  el.textContent = s.state === "waiting" ? "Robot not connected"
    : s.state === "noServer" ? "Server not reachable (is npm start running in pc/robot?)"
    : quiet ? `Robot ${s.ip}: nothing from it for ${Math.round((Date.now() - s.quietSince) / 1000)} s`
    : s.state === "connected" ? `Robot ${s.ip}${s.rssi !== null ? `, ${s.rssi} dBm` : ""}` : `Robot lost at ${new Date(s.at).toLocaleTimeString()}`;
  for (const b of buttons) b.disabled = s.state !== "connected";
  showLive();
}
setInterval(() => { if (robotStatus.state === "connected" && robotStatus.quietSince) showStatus(); }, 1000);
function showLive() {
  const p = livePose, el = $("live");
  const fresh = p && robotStatus.state === "connected" && poseFresh > 0;
  el.textContent = fresh ? `${p.mode}${p.action ? ` · ${p.action}` : ""} · (${(p.x * 100).toFixed(0)}, ${(p.y * 100).toFixed(0)}) cm` : "";
  el.style.display = fresh ? "" : "none";
  $("manual").classList.toggle("on", !!fresh && p.mode === "manual");
  $("idle").classList.toggle("on", !!fresh && p.mode === "idle");
}
setInterval(() => { if (poseFresh > 0) poseFresh--; showLive(); }, 1000); // stale after ~3 s without a pose

function connect() {
  ws = new WebSocket(`ws://${location.host}/`);
  ws.onmessage = e => {
    const message = JSON.parse(e.data);
    if (message.type === "backlog") { $("log").textContent = ""; chars = 0; for (const it of message.items) append(it.text, it.kind, it.command); }
    else if (message.type === "text" || message.type === "note" || message.type === "answer") {
      append(message.text, message.type, message.command);
      // robot detect notes "--- <time> detect <n>: ... ---" when it has saved (objects/api.ts): show it if that's the snapshot shown.
      const detected = message.type === "note" && /^--- \S+ detect (\d+): /.exec(message.text);
      if (detected && boot === boots[0]?.boot_id && Number(detected[1]) === snapshots[index]?.sequence) reloadObjects();
    }
    else if (message.type === "status") { robotStatus = message.status; showStatus(); }
    else if (message.type === "pose") {
      livePose = message.pose;
      poseFresh = 3;
      showLive();
      if (follow && showingLive()) centre();
      if (showingLive()) draw();
    } else if (message.type === "snapshot") {
      // A new boot (the robot started again) always takes over the page: its first
      // snapshot comes when it connects, and the old drive's map must not stay up.
      // Showing the newest snapshot (live), the page moves on to the one that came.
      if (!boots.some(b => b.boot_id === message.boot)) { follow = true; loadBoots(message.boot); }
      else if (message.boot !== boot) return;
      else if (showingLive()) loadSnapshots(boot);
      else readSnapshots(boot).then(draw);
    }
  };
  ws.onclose = () => {
    robotStatus = { state: "noServer" };
    showStatus();
    setTimeout(connect, 2000);
  };
}

window.addEventListener("resize", resize);
resize();
connect();
loadBoots().catch(err => append(`could not load the snapshots: ${err.message}\n`, "note"));
function loadMounting(b) {
  getJson(`/api/mounting?boot=${b}`).then(m => {
    CAM = { x: m.camera.x_m, y: m.camera.y_m, halfFov: Math.atan(m.camera.width_px / 2 / m.camera.f_px), viewM: 3 };
    draw();
  }).catch(err => append(`could not load the mounting: ${err.message}\n`, "note"));
}
