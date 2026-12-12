import assert from "node:assert/strict";
import { test } from "node:test";
import { pictureTurn, type Picture } from "./picture_turn.ts";

// A picture of upright stripes of random width and brightness, seen from `shift` px to the left of
// the scene (the scene moved right by `shift`), lit `gain` times as bright.
function stripes(shift: number, gain = 1): Picture {
  const width = 160, height = 120, pixels = Buffer.alloc(width * height);
  let seed = 7;
  const random = () => (seed = (seed * 16807) % 2147483647) / 2147483647;
  const scene: number[] = [];
  while (scene.length < width + 200) { const v = 40 + 150 * random(), n = 2 + Math.floor(12 * random()); for (let i = 0; i < n; i++) scene.push(v); }
  for (let y = 0; y < height; y++) for (let x = 0; x < width; x++) pixels[y * width + x] = Math.min(255, Math.round(gain * scene[x - shift + 100]));
  return { width, height, pixels };
}

test("the turn between two pictures: the scene moved right is a turn left", () => {
  const f = 188;
  for (const shift of [0, 5, -13, 30]) {
    const t = pictureTurn(stripes(0), stripes(shift, 1.3), f)!;
    assert.ok(Math.abs(t.rad - Math.atan(shift / f)) < 0.2 / f, `shift ${shift}: ${t.rad * f}`);
    assert.ok(t.match > 0.9);
  }
});

test("pictures of different things match badly", () => {
  const noise = (seed: number): Picture => {
    const pixels = Buffer.alloc(160 * 120);
    for (let i = 0; i < pixels.length; i++) pixels[i] = (seed = (seed * 16807) % 2147483647) & 255;
    return { width: 160, height: 120, pixels };
  };
  assert.ok(pictureTurn(noise(3), noise(11), 188)!.match < 0.2);
});
