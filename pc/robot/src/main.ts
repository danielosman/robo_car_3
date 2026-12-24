// RoboCar robot server (doc/ARCHITECTURE.md, the PC): PicoA connects over WiFi, the browser at
// http://127.0.0.1:8081/ shows the robot's map, its snapshots (camera, ToF, colour,
// pose; any one of them back in time), the log, and steers it. All steering goes
// through the command API at /api/robot/ (api/, doc/CLI_API_PLAN.md): the page's and
// the `robot` CLI's commands share one queue, and everyone sees one log (log.ts),
// also written to a file in logs/. The robot's messages (wire.ts) arrive on one TCP
// connection (link.ts); each is stamped by its boot (boot.ts: the message's number,
// the time since power-up, a frame's move) and stored as it comes (store.ts: moves,
// frames, zones, status, snapshots). The camera pictures are PNGs in
// recordings/camera/<boot's folder>/ (snapshot.ts, boot_folders.ts).
// Settings (environment, or .env: .env.example): PORT (HTTP 8081), ROBOT_PORT (4211),
// e.g. for a second server beside a running one; RECORDINGS (the folder for the
// database and the pictures, default recordings/) and ROBOT_DB (the database, default
// <RECORDINGS>/robot2.duckdb); MODEL_API and MODEL (the vision model for robot
// detect); ANNOUNCE_TO (comma-separated addresses, default every network's
// broadcast): a test server announcing only to 127.0.0.1 isn't found by the robot.
import { randomInt } from "node:crypto";
import http from "node:http";
import { createWriteStream } from "node:fs";
import { mkdir, readFile } from "node:fs/promises";
import path from "node:path";
import { fileURLToPath } from "node:url";
import { WebSocketServer, WebSocket } from "ws";
import { getRequestListener } from "@hono/node-server";
import { ROBOT_PORT, RobotLink, broadcastAddresses, type LivePose } from "./link.ts";
import { DB_PATH, RECORDINGS_DIRECTORY, Store } from "./store.ts";
import { handleSnapshotApi, listBoots } from "./snapshots_api.ts";
import { CellMaps } from "./maps/cell_map.ts";
import { OutlineMaps } from "./maps/outline/index.ts";
import { ingest } from "./ingest.ts";
import { BootFolders } from "./boot_folders.ts";
import { Log } from "./log.ts";
import { LiveRobot } from "./live.ts";
import { wireCheck, type Corrected, type Hello } from "./wire.ts";
import { timeLimitMs } from "./api/commands.ts";
import { CommandRunner, StoredSnapshots } from "./api/runner.ts";
import { Corrections } from "./api/corrections.ts";
import { CommandQueue } from "./api/queue.ts";
import { createApi } from "./api/routes.ts";
import { MODEL, MODEL_API, openAiChat } from "./objects/model.ts";

const root = path.join(path.dirname(fileURLToPath(import.meta.url)), "..");
const HTTP_PORT = Number(process.env.PORT ?? 8081);

async function main(): Promise<void> {
  await mkdir(path.join(root, "logs"), { recursive: true });
  await mkdir(RECORDINGS_DIRECTORY, { recursive: true });
  const stamp = new Date().toLocaleString("sv-SE").replace(/[ :]/g, "-"); // local time, sortable
  const logPath = path.join(root, "logs", `${stamp}.log`);
  const logFile = createWriteStream(logPath, { flags: "a" });

  const clients = new Set<WebSocket>();
  const send = (ws: WebSocket, message: unknown) => { if (ws.readyState === WebSocket.OPEN) ws.send(JSON.stringify(message)); };
  const broadcast = (message: unknown) => { for (const ws of clients) send(ws, message); };
  const log = new Log(logFile);
  log.on("item", item => broadcast({ type: item.kind, text: item.text, command: item.command }));
  const note = (text: string) => log.note(text);

  const bootFolders = new BootFolders(RECORDINGS_DIRECTORY);  // the robot's boot ids to our folder names
  const store = new Store(DB_PATH);
  store.onError = err => note(`the robot's data NOT stored: ${err.message}`);
  const maps = new CellMaps(store, note);  // the PC's cell map, built from the store when read
  const outlines = new OutlineMaps(store, maps, note);  // the PC's outline maps, brought up to each snapshot as it comes
  maps.placeBy(outlines);  // the PC's cell map placed by the corrected pose too
  const live = new LiveRobot();
  const stored = new StoredSnapshots();
  const announceTo = process.env.ANNOUNCE_TO ? process.env.ANNOUNCE_TO.split(",") : [];
  const robot = new RobotLink({ robotPort: Number(process.env.ROBOT_PORT ?? ROBOT_PORT), announceTo });

  // What the robot sends, stored in the order it came (ingest.ts); the page and the API told.
  ingest(robot, store, { recordingsDirectory: RECORDINGS_DIRECTORY, bootFolders, note, stored: s => {
    stored.add(s.bootId, s.sequence);
    void outlines.added(s.bootId, s.sequence);  // queued before the page's read of it
    broadcast({ type: "snapshot", boot: s.bootId, sequence: s.sequence });
  } });
  // The PC's correction sent to the robot between moves (step F); every pose the robot
  // sends is corrected by the one it applies: the store and the page get them raw.
  // Off until the correction is better than odometry (the 15 Nov drive): robot config correct on.
  const config = { autoSnap: true, correct: false };
  const corrections = new Corrections(new CommandRunner(robot, stored, timeLimitMs, randomInt(1, 2 ** 30)), { live, snapshots: stored, outlines, store, note, config });
  const rawPose = (p: LivePose) => corrections.raw(live.boot, p);
  const queue = new CommandQueue(corrections, (a, sender) => log.answer(a, sender));
  robot.on("hello", (h: Hello) => { if (live.boot && live.boot !== h.bootId) queue.robotRestarted(); live.setBoot(h.bootId); corrections.robotHas(h.bootId).catch(err => note(`the robot's correction NOT read: ${(err as Error).message}`)); });
  robot.on("corrected", (c: Corrected) => corrections.heard(live.boot, c));
  robot.on("pose", (p: LivePose) => { live.setPose(p); broadcast({ type: "pose", pose: rawPose(p) }); });
  robot.on("text", (text: string) => log.text(text));
  robot.on("note", note);
  robot.on("status", status => { live.setStatus(status); broadcast({ type: "status", status }); });
  robot.on("mapCleared", () => note("the robot's map was cleared (its own 6 x 6 m map; the PC's are kept)"));
  const chat = openAiChat(MODEL_API, MODEL, note);
  const api = getRequestListener(createApi({ store, maps, outlines, live, queue, log, snapshots: stored, config,
                                              recordingsDirectory: RECORDINGS_DIRECTORY, bootFolders, chat, modelName: MODEL }).fetch);
  await robot.start();
  if (!wireCheck()) note("wire: the message table is wrong (two types share a number, or a ToF format is too big; wire.ts, tof_format.ts): the robot's messages can't be read");
  note(`server started; announcing on ${(announceTo.length ? announceTo : broadcastAddresses()).join(", ") || "no network"}; ` +
       `log ${path.relative(root, logPath)}; database ${path.relative(root, DB_PATH)}`);
  void buildNewestOutline(store, bootFolders, outlines, note);

  const files: Record<string, [string, string]> = {
    "/": ["app.html", "text/html"],
    "/app.js": ["app.js", "text/javascript"],
  };
  const server = http.createServer(async (req, res) => {
    if (/^\/api\/robot(\/|$|\?)/.test(req.url ?? "")) { await api(req, res); return; }
    if (await handleSnapshotApi(req, res, store, RECORDINGS_DIRECTORY, bootFolders, maps, outlines)) return;
    const file = files[new URL(req.url ?? "/", "http://localhost").pathname];
    if (!file) { res.writeHead(404); res.end("not found"); return; }
    try {
      const data = await readFile(path.join(root, "public", file[0]));
      res.writeHead(200, { "content-type": file[1], "cache-control": "no-store" });
      res.end(data);
    } catch { res.writeHead(500); res.end("cannot read the page"); }
  });
  // The page's live feed: the log, the robot's status and pose, new snapshots. It
  // takes nothing back: the page steers through the API.
  const wss = new WebSocketServer({ server, maxPayload: 256 });
  wss.on("connection", ws => {
    clients.add(ws);
    send(ws, { type: "backlog", items: log.backlog() });
    send(ws, { type: "status", status: robot.status });
    if (live.pose) send(ws, { type: "pose", pose: rawPose(live.pose) });
    ws.on("close", () => clients.delete(ws));
    ws.on("error", () => clients.delete(ws));
  });
  server.listen(HTTP_PORT, "127.0.0.1", () => console.log(`Open http://127.0.0.1:${HTTP_PORT}/`));
}

// The newest boot's outline map up to its last snapshot, built in the background after a
// start (it replays every frame of the boot: ~35 s for a long run), so the page, which
// opens on that snapshot, usually finds it ready. The outline maps keep it.
async function buildNewestOutline(store: Store, bootFolders: BootFolders, outlines: OutlineMaps, note: (text: string) => void): Promise<void> {
  try {
    const [newest] = await listBoots(store, bootFolders);
    if (!newest) return;
    const started = Date.now();
    await outlines.at(String(newest.boot_id), Number(newest.last_sequence));
    note(`outline map of the newest run (boot ${newest.boot_id}, snapshot ${newest.last_sequence}) built in ${((Date.now() - started) / 1000).toFixed(0)} s`);
  } catch (err) { note(`outline map of the newest run NOT built: ${(err as Error).message}`); }
}

main().catch(err => { console.error(err); process.exit(1); });
