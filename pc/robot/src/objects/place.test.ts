// Tests for place.ts and labels.ts' check: a box's bottom edge on the floor, through the
// camera as common/mounting.json has it; its front edge in the map frame; the
// prompts say the camera's height. Run with `npm test`.
import { test } from "node:test";
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { cameraGeometry, floorPoint, place } from "./place.ts";
import { checkReport } from "./labels.ts";
import { loadMounting, type Mounting } from "../mounting.ts";

// The camera as common/mounting.json has it now (a boot's own copy is one of these).
const CAMERA_GEOMETRY = cameraGeometry(loadMounting());
// A level camera, so the rows below are easy to work out (the mounting's tilt may change; one test below tilts it).
const CAM = { ...CAMERA_GEOMETRY, tiltRad: 0 };
const near = (a: number | null, b: number, eps = 1e-3) => assert.ok(a !== null && Math.abs(a - b) < eps, `${a} is not ${b}`);
// The 0-1000 row whose floor point is d m ahead of a level camera.
const rowAt = (d: number) => (CAM.height / 2 + CAM.focalPx * CAM.z / d) / CAM.height * 1000;
const origin = { x: 0, y: 0, yaw: 0, pitch: 0 };

test("a box's bottom edge 1 m ahead: the front edge's middle, width and direction", () => {
  const p = place({ label: "chair", bbox: [300, 400, rowAt(1), 600] }, origin, CAM);
  assert.equal(p.floor, "floor");
  near(p.distanceM, 1);
  near(p.width, 32 / CAM.focalPx);     // 32 px at 1 m
  near(p.angle, -Math.PI / 2);         // from its left end to its right end: towards -y
  near(p.cx, CAM.x + 1);               // the front edge's middle
  near(p.cy, CAM.y);
});

test("in the map frame: the robot's pose turns and moves it", () => {
  const p = place({ label: "chair", bbox: [300, 400, rowAt(1), 600] }, { x: 1, y: 2, yaw: Math.PI / 2, pitch: 0 }, CAM);
  near(p.cx, 1 - CAM.y);
  near(p.cy, 2 + CAM.x + 1);
  near(p.angle, 0);
});

test("off to the side: the bearing from the column", () => {
  const p = place({ label: "box", bbox: [300, 0, rowAt(2), 100] }, origin, CAM);
  const [fx, fy] = floorPoint(8, CAM.height / 2 + CAM.focalPx * CAM.z / 2, 0, CAM)!;
  near(Math.atan2(fy - CAM.y, fx - CAM.x), Math.atan(72 / CAM.focalPx));
  assert.ok(p.cy! > 0.5, "to the left");
});

test("not on the floor: at or above the horizon, too far; cut off at the bottom", () => {
  assert.equal(place({ label: "sofa", bbox: [100, 0, 500, 1000] }, origin, CAM).floor, "above_horizon");
  assert.equal(place({ label: "sofa", bbox: [100, 0, 480, 1000] }, origin, CAM).cx, null);
  assert.equal(place({ label: "table", bbox: [300, 400, rowAt(6), 600] }, origin, CAM).floor, "too_far");
  const cut = place({ label: "chair", bbox: [300, 400, 1000, 600] }, origin, CAM);
  assert.equal(cut.floor, "cut_off");
  near(cut.distanceM, CAM.focalPx * CAM.z / (CAM.height / 2)); // the bottom row: ~26 cm
});

test("the robot's pitch: nose up puts the same row further away", () => {
  const up = place({ label: "chair", bbox: [300, 400, rowAt(1), 600] }, { ...origin, pitch: 1 * Math.PI / 180 }, CAM);
  // 1 m ahead the floor is atan(z / 1 m) below the horizon; 1° less of that is further.
  near(up.distanceM, CAM.z / Math.tan(Math.atan(CAM.z) - Math.PI / 180));
  assert.ok(up.distanceM! > 1.15, `${up.distanceM}`);
});

test("the box's size against its label's: a 20 cm doorway too small, a 45 cm chair ok, a box cut at a side unknown", () => {
  const box = (label: "doorway" | "chair" | "sofa", widthM: number, x1 = 400, d = 1) =>
    place({ label, bbox: [300, x1, rowAt(d), x1 + widthM / d * CAM.focalPx / CAM.width * 1000] }, origin, CAM);
  const doorway = box("doorway", 0.2);
  near(doorway.width, 0.2);
  assert.equal(doorway.size, "too_small");    // under half of 70 cm
  assert.equal(box("chair", 0.45).size, "ok");
  assert.equal(box("chair", 0.19).size, "too_small");  // under half of 40 cm
  assert.equal(box("chair", 0.21).size, "ok");
  assert.equal(box("chair", 1.5, 100, 3).size, "too_big");     // over twice 70 cm
  assert.equal(box("sofa", 0.55, 300, 2).size, "too_small", "the pouf called sofa (under half of 150 cm): only shown");
  assert.equal(box("chair", 0.1, 0).size, "unknown", "cut at the left side: only at least this wide");
  assert.equal(place({ label: "chair", bbox: [300, 900, rowAt(1), 1000] }, origin, CAM).size, "unknown", "cut at the right side");
  assert.equal(place({ label: "chair", bbox: [300, 400, 1000, 410] }, origin, CAM).size, "unknown", "cut off at the bottom");
  const sky = place({ label: "chair", bbox: [100, 400, 400, 410] }, origin, CAM);
  assert.deepEqual([sky.size, sky.width], ["unknown", null], "not placed");
});

test("checkReport: labels from the list, boxes on 0-1000, what to fix", () => {
  assert.deepEqual(checkReport({ objects: [{ label: "chair", bbox: [10, 20, 30.4, 40], confidence: 72.6 }] }),
                   { ok: true, detections: [{ label: "chair", bbox: [10, 20, 30, 40], confidence: 73 }] });
  assert.deepEqual(checkReport({ objects: [] }), { ok: true, detections: [] });
  const bad = checkReport({ objects: [{ label: "pouf", bbox: [10, 20, 30, 40], confidence: 50 }, { label: "box", bbox: [50, 20, 30, 40], confidence: 50 },
                                      { label: "box", bbox: [10, 20, 30, 1200], confidence: 50 }, { label: "box", bbox: [1, 2], confidence: 50 },
                                      { label: "box", bbox: [10, 20, 30, 40] }, { label: "box", bbox: [10, 20, 30, 40], confidence: 120 }] });
  assert.equal(bad.ok, false);
  const errors = (bad as { errors: string[] }).errors;
  assert.match(errors[0], /objects\[0\]: label "pouf" is not one of: chair, .*object\. Use object if nothing fits/);
  assert.match(errors[1], /objects\[1\]: bbox must have ymin < ymax/);
  assert.match(errors[2], /objects\[2\]: bbox values must be 0-1000/);
  assert.match(errors[3], /objects\[3\]: bbox must be four numbers/);
  assert.match(errors[4], /objects\[4\]: confidence must be a number 0-100/);
  assert.match(errors[5], /objects\[5\]: confidence must be a number 0-100/);
  assert.equal(checkReport({ objects: [{ label: "wall", bbox: [10, 20, 30, 40], confidence: 50 }] }).ok, false);
  assert.equal(checkReport([{ label: "chair" }]).ok, false);
  assert.equal(checkReport(null).ok, false);
});

test("the camera's tilt: looking down puts the same row closer, like the robot's nose down", () => {
  const box = { label: "chair" as const, bbox: [300, 400, rowAt(1), 600] as [number, number, number, number] };
  const down = place(box, origin, { ...CAM, tiltRad: -1 * Math.PI / 180 }), noseDown = place(box, { ...origin, pitch: -1 * Math.PI / 180 }, CAM);
  assert.ok(down.distanceM! < 0.9, `${down.distanceM}`);
  near(down.distanceM, noseDown.distanceM!);
  near(place(box, origin, CAMERA_GEOMETRY).distanceM, place(box, { ...origin, pitch: CAMERA_GEOMETRY.tiltRad }, CAM).distanceM!); // the mounting's tilt
});

test("the camera's numbers are the mounting's", () => {
  const m = loadMounting();
  assert.equal(CAMERA_GEOMETRY.z, m.camera.z_m);
  // Each field from its own: a made-up mounting with every number different.
  const made: Mounting = { ...m, camera: { x_m: 0.01, y_m: 0.02, z_m: 0.3, f_px: 200, tilt_deg: -2, width_px: 320, height_px: 240 } };
  assert.deepEqual(cameraGeometry(made), { x: 0.01, y: 0.02, z: 0.3, focalPx: 200, tiltRad: -2 * Math.PI / 180, width: 320, height: 240 });
  // The same row from a higher camera is further away, in proportion (10.8 cm now, 8.8 before the lift).
  const box = { label: "chair" as const, bbox: [300, 400, 700, 600] as [number, number, number, number] };
  near(place(box, origin, { ...CAM, z: 0.108 }).distanceM, place(box, origin, { ...CAM, z: 0.088 }).distanceM! * 0.108 / 0.088);
});

test("the prompts tell the model the camera's height", () => {
  const cm = `${(loadMounting().camera.z_m * 100).toFixed(1)} cm above the floor`;
  for (const f of ["system_prompt_gemma4.md", "system_prompt_qwen.md"])
    assert.ok(readFileSync(new URL(`./${f}`, import.meta.url), "utf8").includes(cm), `${f} doesn't say "${cm}"`);
});
