// Places a detection's box on the floor (doc/OBJECTS_PLAN.md, "Placing one box"): the
// box's bottom edge is where the object meets the floor, so the rays through its two
// bottom corners, from the camera down to the floor, give the object's front edge in
// the map: its middle, width and direction. Camera only: no ToF yet. The object's
// rectangle (its depth) is worked out from all its boxes (link.ts).
import { TYPICAL_SIZE, type Detection, type Label } from "./labels.ts";
import type { Mounting } from "../mounting.ts";

// The camera in the robot frame (x forward, y left, z up, m), from a mounting: the
// boot's own copy (boot.ts, store.ts mountingOf), so a snapshot is placed with the
// numbers of when it was taken (common/mounting.json's numbers and how they were
// found: doc/CAMERA_PARAMS.md). tiltRad: + = up, on top of the robot's pitch.
export interface CameraGeometry { x: number; y: number; z: number; width: number; height: number; focalPx: number; tiltRad: number }

export function cameraGeometry(m: Mounting): CameraGeometry {
  const c = m.camera;
  return { x: c.x_m, y: c.y_m, z: c.z_m, width: c.width_px, height: c.height_px, focalPx: c.f_px, tiltRad: c.tilt_deg * Math.PI / 180 };
}

const MAX_M = 5;          // further than this along the floor: too far to place
const CUT_OFF = 995;      // a bottom edge this low (0-1000) touches the picture's bottom
const SIDE = 5;           // a side this close to the picture's left or right edge (0-1000) is cut there

// floor: the bottom edge meets the floor where it says; cut_off: the box reaches the
// bottom of the picture, so the object is at most this far; above_horizon: the bottom
// edge doesn't look down at the floor; too_far: further than MAX_M.
export type Floor = "floor" | "cut_off" | "above_horizon" | "too_far";

// The width the box implies against its label's (TYPICAL_SIZE): too_small under half the
// smallest, too_big over twice the largest, else ok. unknown: the width is only a bound
// (a side cut at the picture's edge: at least; the bottom cut: at most), or none. Only shown: labels
// wobble, and chair and table legs come as real 3-12 cm boxes.
export type Size = "ok" | "too_small" | "too_big" | "unknown";

export interface Placed {
  label: Label;
  floor: Floor;
  distanceM: number | null;      // from the camera to the front edge's middle, along the floor
  // The front edge in the map frame (m, rad; null: not placed): its middle, its width, and
  // its direction (left end to right end, as the camera sees it, + = left of x).
  cx: number | null; cy: number | null; width: number | null; angle: number | null;
  size: Size;
}

export interface SnapshotPoseLike { x: number; y: number; yaw: number; pitch: number }

// Where the ray through picture point (px, py) (pixels, continuous: 0 the top left
// corner, 160 the right edge) meets the floor, in the robot frame; null if it doesn't
// look down.
export function floorPoint(px: number, py: number, pitch: number, cam: CameraGeometry): [number, number] | null {
  const f = cam.focalPx, left = cam.width / 2 - px, up = cam.height / 2 - py;
  const t = pitch + cam.tiltRad; // nose up turns the ray up
  const fwd = f * Math.cos(t) - up * Math.sin(t), upW = f * Math.sin(t) + up * Math.cos(t);
  if (upW >= -1e-6) return null;
  const k = cam.z / -upW;
  return [cam.x + k * fwd, cam.y + k * left];
}

export function place(d: Pick<Detection, "label" | "bbox">, pose: SnapshotPoseLike, cam: CameraGeometry): Placed {
  // The box is y first on 0-1000 (labels.ts): [ymin, xmin, ymax, xmax]. ymin isn't used.
  const [, x1, y2, x2] = d.bbox;
  const none = (floor: Floor, distanceM: number | null = null): Placed =>
    ({ label: d.label, floor, distanceM, cx: null, cy: null, width: null, angle: null, size: "unknown" });
  // 0-1000 to the picture's pixels, x across and y down; from here on everything is x first.
  const px = (v: number) => v / 1000 * cam.width, py = (v: number) => v / 1000 * cam.height;
  const bottom = py(Math.min(y2, 1000));
  const a = floorPoint(px(x1), bottom, pose.pitch, cam), b = floorPoint(px(x2), bottom, pose.pitch, cam);
  const mid = floorPoint(px((x1 + x2) / 2), bottom, pose.pitch, cam);
  if (!a || !b || !mid) return none("above_horizon");
  const distanceM = Math.hypot(mid[0] - cam.x, mid[1] - cam.y);
  if (distanceM > MAX_M) return none("too_far", distanceM);

  // Robot frame to map frame.
  const c = Math.cos(pose.yaw), s = Math.sin(pose.yaw);
  const map = ([rx, ry]: [number, number]): [number, number] => [pose.x + c * rx - s * ry, pose.y + s * rx + c * ry];
  const [ax, ay] = map(a), [bx, by] = map(b), [mx, my] = map(mid);
  const width = Math.hypot(bx - ax, by - ay), angle = Math.atan2(by - ay, bx - ax);
  const floor: Floor = y2 >= CUT_OFF ? "cut_off" : "floor", [low, high] = TYPICAL_SIZE[d.label].width, cm = width * 100;
  const size: Size = floor !== "floor" || x1 <= SIDE || x2 >= 1000 - SIDE ? "unknown" : cm < low / 2 ? "too_small" : cm > 2 * high ? "too_big" : "ok";
  return { label: d.label, floor, distanceM, cx: mx, cy: my, width, angle, size };
}
