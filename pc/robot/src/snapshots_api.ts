// The viewer's snapshot data (doc/ARCHITECTURE.md, the PC; snapshot.ts):
//   GET /api/boots                         each boot with snapshots: its folder name, how many, first and last
//   GET /api/snapshots?boot=<id>           a boot's snapshots for the timeline: when, why, the action, the pose
//   GET /api/snapshots/<boot>/<sequence>        one snapshot: its row, the ToF frame (its 64 zones, each also in the world,
//                                          placed by the PC's cell map helper; the 8 x 8 grid), the camera features
//   GET /api/snapshots/<boot>/<sequence>/map    the PC's cell map then (maps/cell_map.ts: the boot's frames that came
//                                          before the snapshot): its window's columns over its whole-house
//                                          tiles, where the robot was, and the path it drove since power-up
//   GET /api/snapshots/<boot>/<sequence>/outline  the PC's outline maps then (maps/outline): each band's
//                                          edges as coloured lines, the pose correction then, and the
//                                          robot, its path and the snapshots placed by the corrected pose
//   GET /api/snapshots/<boot>/<sequence>/objects  what robot detect found in its picture, and the boot's
//                                          objects on the map up to it, worked out from the boxes in the
//                                          corrected map frame (objects/db.ts pageObjects): drawn as they are
//   GET /camera/<boot>/<sequence>.png           the camera picture (its file: camera/<boot's folder>/)
//   GET /api/mounting?boot=<id>            where the sensors sat for that boot: its own copy (boot.ts); without a
//                                          boot (or one the store doesn't know), the file now (common/mounting.json)
import type http from "node:http";
import { readFile } from "node:fs/promises";
import path from "node:path";
import type { Store } from "./store.ts";
import type { Pose } from "./link.ts";
import { parseSnapshot, tileColumns } from "./snapshot.ts";
import type { CellMaps, CellMapView } from "./maps/cell_map.ts";
import { outlineStrokes, type OutlineMaps, type OutlineView } from "./maps/outline/index.ts";
import { pageObjects } from "./objects/db.ts";
import type { BootFolders } from "./boot_folders.ts";
import { loadMounting } from "./mounting.ts";
import { COMPACT_BEYOND_MM, zoneAt } from "./tof_format.ts";

const BOOT = /^[0-9a-f]{8}$/;

export interface MapView {
  // cells: the robot's bytes as it holds them (cell_map.h): layers G, L1, L2 one after the other, each
  // [ix * cellsY + iy]; columns and confidence are computed from them.
  window: { originX: number; originY: number; cellsX: number; cellsY: number; cells: Buffer; columns: number[]; confidence: number[] };
  tiles: { tx: number; ty: number; columns: number[] }[];
  robot: Pose | null;          // the snapshot's pose
  path: { x: number; y: number }[];
}

const bytes = (v: unknown): Buffer => Buffer.from((v as { bytes: Uint8Array }).bytes);

// The boots with snapshots, newest first (the page shows the first; main.ts builds its
// outline map at start); last_sequence: its last snapshot; folder: the boot's folder name (YYYYMMDDHHMM,
// boot_folders.ts), what the page shows; the boot id if it has none.
export async function listBoots(store: Store, bootFolders: BootFolders) {
  const boots = await store.query(`SELECT boot_id, count(*) AS snapshots, strftime(min(arrived_at), '%Y-%m-%d %H:%M:%S') AS first,
    strftime(max(arrived_at), '%Y-%m-%d %H:%M:%S') AS last, max(sequence) AS last_sequence FROM snapshots GROUP BY boot_id ORDER BY max(arrived_at) DESC`);
  return boots.map((b): Record<string, unknown> => ({ ...b, folder: bootFolders.knownFolder(String(b.boot_id)) ?? String(b.boot_id) }));
}

export async function listSnapshots(store: Store, boot: string) {
  if (!BOOT.test(boot)) throw new Error(`not a boot id: ${boot}`);
  return store.query(`SELECT sequence, strftime(arrived_at, '%H:%M:%S') AS arrived, robot_clock_us, why, action, end_reason, running, mode,
    round(x, 4) AS x, round(y, 4) AS y, round(yaw, 4) AS yaw, image IS NOT NULL AS has_image, round(lux, 1) AS lux
    FROM snapshots WHERE boot_id = '${boot}' ORDER BY sequence`);
}

export async function snapshotDetail(store: Store, boot: string, sequence: number) {
  if (!BOOT.test(boot) || !Number.isInteger(sequence)) throw new Error("not a snapshot");
  const id = `${boot}-${sequence}`;
  const [row] = await store.query(`SELECT * EXCLUDE (color_raw, bytes), strftime(arrived_at, '%Y-%m-%d %H:%M:%S') AS arrived
    FROM snapshots WHERE snapshot_id = '${id}'`);
  if (!row) return null;
  const zones = await store.query(`SELECT row, col, distance_mm, kind, signal, sigma_mm, targets,
    FROM snapshot_zones WHERE snapshot_id = '${id}' ORDER BY row, col`);
  // The grid as the robot sees it (row 1 at the top, column 1 on the left): each zone's
  // reading and how sure (sure, less_sure, unsure); null: nothing in range.
  const grid: ({ mm: number; kind: string; beyond: boolean } | null)[][] = Array.from({ length: 8 }, () => Array(8).fill(null));
  for (const z of zones) {
    const r = Number(z.row) - 1, c = Number(z.col) - 1, kind = String(z.kind), mm = Number(z.distance_mm);
    if (r < 0 || r > 7 || c < 0 || c > 7 || kind === "nothing") continue;
    grid[r][c] = { mm, kind, beyond: kind !== "unsure" && mm >= COMPACT_BEYOND_MM };
  }
  const features = await store.query(`SELECT id, age, flags, x, y, dx, dy, round(strength, 2) AS strength, round(match, 3) AS match
    FROM snapshot_features WHERE snapshot_id = '${id}' ORDER BY id`);
  return { snapshot: row, zones, grid, features };
}

// A map's cells as the page and robot map show them.
export function mapViewOfCells(v: CellMapView, robot: Pose | null, path: MapView["path"]): MapView {
  return {
    window: { originX: v.originX, originY: v.originY, cellsX: v.cellsX, cellsY: v.cellsY, cells: v.cells, columns: v.columns, confidence: v.confidence },
    tiles: v.tiles.map(t => ({ tx: t.tx, ty: t.ty, columns: tileColumns(t) })),
    robot, path,
  };
}

// The PC's cell map at a snapshot: the boot's frames that came before it, the snapshot's
// pose, the path since power-up (both corrected, as the frames are placed; raw odometry without a placement).
export async function cellMapAt(store: Store, maps: CellMaps, boot: string, sequence: number): Promise<MapView | null> {
  if (!BOOT.test(boot) || !Number.isInteger(sequence)) throw new Error("not a snapshot");
  const at = await maps.viewAtSnapshot(boot, sequence);
  return at && mapViewOfCells(at.view, at.pose, at.path ?? await store.path(boot, sequence));
}

// A snapshot for the page: snapshotDetail, each zone with its reading in the world (x, y,
// z, m; null without a pose or a valid reading), placed by the PC's cell map helper from
// the snapshot's own ToF frame; its pose and its frame's as raw odometry (the page corrects them).
export async function snapshotForPage(store: Store, maps: CellMaps, boot: string, sequence: number) {
  const d = await snapshotDetail(store, boot, sequence);
  if (!d) return null;
  const [row] = await store.read(async c => (await c.runAndReadAll("SELECT message_number, bytes FROM snapshots WHERE boot_id = $1 AND sequence = $2",
    [boot, sequence])).getRowObjects());
  const m = Number(row.message_number), sent = parseSnapshot(bytes(row.bytes)).tof, frame = sent && await store.rawPose(boot, m, sent);
  const rays = frame ? await maps.rays(boot, frame) : [];
  const round = (v: number) => Number(v.toFixed(3));
  const zones = d.zones.map((z): Record<string, unknown> => {
    const r = rays[zoneAt(Number(z.row), Number(z.col))];
    return { ...z, x: r ? round(r.point[0]) : null, y: r ? round(r.point[1]) : null, z: r ? round(r.point[2]) : null };
  });
  // The snapshot's own pose raw too: the page corrects everything it draws (one rule).
  const p = d.snapshot, pose = p.x === null || p.x === undefined ? null
    : await store.rawPose(boot, m, { x: Number(p.x), y: Number(p.y), yaw: Number(p.yaw) });
  return { ...d, snapshot: pose ? { ...p, ...pose } : p, zones };
}

// The map for the page: the columns it draws, without the robot's cell bytes.
function pageMap(view: MapView | null) {
  if (!view) return null;
  const w = view.window;
  return { ...view, window: { originX: w.originX, originY: w.originY, cellsX: w.cellsX, cellsY: w.cellsY, columns: w.columns, confidence: w.confidence } };
}

// The outline maps for the page: each band's edges as lines [ax, ay, bx, by] (m, to the mm)
// with their colours (#rrggbb), the faint ones first.
function pageOutline(view: OutlineView | null) {
  if (!view) return null;
  const mm = (v: number) => Math.round(v * 1000) / 1000, hex = (rgb: readonly number[]) => `#${rgb.map(v => v.toString(16).padStart(2, "0")).join("")}`;
  const { bands, ...rest } = view;
  return { ...rest, bands: bands.map(o => ({ band: o.band, strokes: outlineStrokes(o).map(s => [mm(s.ax), mm(s.ay), mm(s.bx), mm(s.by), hex(s.rgb)]) })) };
}

// Answers the snapshot requests; false if the URL isn't one of them. directory: recordings/.
export async function handleSnapshotApi(req: http.IncomingMessage, res: http.ServerResponse, store: Store, directory: string,
                                        bootFolders: BootFolders, maps: CellMaps, outlines: OutlineMaps): Promise<boolean> {
  if (req.method !== "GET") return false;
  const url = new URL(req.url ?? "/", "http://localhost");
  const send = (code: number, body: unknown) => {
    res.writeHead(code, { "content-type": "application/json", "cache-control": "no-store" });
    res.end(JSON.stringify(body));
  };
  try {
    if (url.pathname === "/api/mounting") {
      const boot = url.searchParams.get("boot") ?? "";
      send(200, (BOOT.test(boot) && await store.mountingOf(boot)) || loadMounting());
      return true;
    }
    if (url.pathname === "/api/boots") { send(200, await listBoots(store, bootFolders)); return true; }
    if (url.pathname === "/api/snapshots") { send(200, await listSnapshots(store, url.searchParams.get("boot") ?? "")); return true; }
    const one = /^\/api\/snapshots\/([0-9a-f]{8})\/(\d+)(\/map|\/outline|\/objects)?$/.exec(url.pathname);
    if (one) {
      const boot = one[1], sequence = Number(one[2]);
      const body = one[3] === "/map" ? pageMap(await cellMapAt(store, maps, boot, sequence))
        : one[3] === "/outline" ? pageOutline(await outlines.at(boot, sequence))
        : one[3] === "/objects" ? await pageObjects(store, outlines, maps, boot, sequence)
        : await snapshotForPage(store, maps, boot, sequence);
      if (body) send(200, body); else send(404, { error: "no such snapshot" });
      return true;
    }
    const png = /^\/camera\/([0-9a-f]{8})\/(\d+)\.png$/.exec(url.pathname);
    if (png) {
      try {
        // The URL has the boot id; the picture's file (in the boot's folder) is in its row.
        const [row] = await store.query(`SELECT image FROM snapshots WHERE snapshot_id = '${png[1]}-${Number(png[2])}'`);
        if (!row?.image) throw new Error("no picture");
        const data = await readFile(path.join(directory, String(row.image)));
        res.writeHead(200, { "content-type": "image/png", "cache-control": "max-age=86400" });
        res.end(data);
      } catch { res.writeHead(404); res.end("no picture"); }
      return true;
    }
  } catch (err) {
    send(500, { error: (err as Error).message });
    return true;
  }
  return false;
}
