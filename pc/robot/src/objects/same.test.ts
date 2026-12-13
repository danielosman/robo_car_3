// Tests for same.ts (the "same object?" answer checked) and crop.ts (a box zoomed in). Run with `npm test`.
import { test } from "node:test";
import assert from "node:assert/strict";
import { inflateSync } from "node:zlib";
import { checkDecide } from "./same.ts";
import { cropOf } from "./crop.ts";
import { grayPng } from "../snapshot.ts";

test("decide: a right call gives the answer by meaning; a wrong label or reason goes back with what to fix", () => {
  const ok = checkDecide("decide", JSON.stringify({ same: false, first_label: "chair", second_label: "table", reasons: ["different_shape"], note: "legs" }));
  assert.deepEqual(ok, { ok: true, value: { answer: { same: false, labels: ["chair", "table"] }, reasons: ["different_shape"], note: "legs" } });
  const bad = checkDecide("decide", JSON.stringify({ same: "yes", first_label: "stool", second_label: "table", reasons: ["looks"] }));
  assert.equal(bad.ok, false);
  assert.equal(!bad.ok && bad.errors.length, 3);
  assert.equal(checkDecide("report_objects", "{}").ok, false);
});

test("crop: the box with a 35 % margin, enlarged by a whole factor to fit 768 × 576, the box in red", () => {
  const picture = grayPng(160, 120, Buffer.alloc(160 * 120, 100));
  const png = cropOf(picture, [250, 250, 750, 750]);  // 80 × 60 px: with margins 136 × 102 → ×5
  const width = png.readUInt32BE(16), height = png.readUInt32BE(20);
  assert.deepEqual([width, height], [136 * 5, 102 * 5]);
  // The pixels (RGB, each row after a filter byte): the box's corner red, the middle grey.
  const raw = inflateSync(png.subarray(41, png.length - 12)), at = (x: number, y: number) => [...raw.subarray(y * (width * 3 + 1) + 1 + x * 3, y * (width * 3 + 1) + 4 + x * 3)];
  assert.deepEqual(at(28 * 5 + 1, 21 * 5 + 1), [255, 0, 0]);
  assert.deepEqual(at(width / 2, height / 2), [100, 100, 100]);
});
