// A box zoomed in for the model (doc/OBJECT_PLACING_PLAN.md, "Questions to the model"):
// the camera picture cropped round the box with a 35 % margin each side (at least 8 px),
// enlarged by nearest neighbour by the largest whole factor that fits 768 × 576 (the size
// llama.cpp passes through unchanged), the box drawn on it in red, 4 px wide (after enlarging).
import { readGrayPng, rgbPng } from "../snapshot.ts";
import type { Detection } from "./labels.ts";

const FIT = { width: 768, height: 576 }, MARGIN = 0.35, MIN_MARGIN_PX = 8, LINE_PX = 4;

export function cropOf(picture: Buffer, bbox: Detection["bbox"]): Buffer {
  const src = readGrayPng(picture), W = src.width, H = src.height;
  const [y1, x1, y2, x2] = [bbox[0] / 1000 * H, bbox[1] / 1000 * W, bbox[2] / 1000 * H, bbox[3] / 1000 * W];
  const mx = Math.max(MIN_MARGIN_PX, (x2 - x1) * MARGIN), my = Math.max(MIN_MARGIN_PX, (y2 - y1) * MARGIN);
  const cx0 = Math.max(0, Math.floor(x1 - mx)), cx1 = Math.min(W, Math.ceil(x2 + mx)), cy0 = Math.max(0, Math.floor(y1 - my)), cy1 = Math.min(H, Math.ceil(y2 + my));
  const cw = cx1 - cx0, ch = cy1 - cy0, k = Math.max(1, Math.floor(Math.min(FIT.width / cw, FIT.height / ch)));
  const ow = cw * k, oh = ch * k, out = Buffer.alloc(ow * oh * 3);
  for (let y = 0; y < oh; y++)
    for (let x = 0; x < ow; x++) {
      const v = src.pixels[(cy0 + Math.floor(y / k)) * W + cx0 + Math.floor(x / k)], at = (y * ow + x) * 3;
      out[at] = out[at + 1] = out[at + 2] = v;
    }
  // The box's edges in the enlarged crop, the line inside them.
  const bx0 = Math.round((x1 - cx0) * k), bx1 = Math.round((x2 - cx0) * k) - 1, by0 = Math.round((y1 - cy0) * k), by1 = Math.round((y2 - cy0) * k) - 1;
  const red = (x: number, y: number) => {
    if (x < 0 || y < 0 || x >= ow || y >= oh) return;
    const at = (y * ow + x) * 3;
    out[at] = 255; out[at + 1] = 0; out[at + 2] = 0;
  };
  for (let t = 0; t < LINE_PX; t++) {
    for (let x = bx0; x <= bx1; x++) { red(x, by0 + t); red(x, by1 - t); }
    for (let y = by0; y <= by1; y++) { red(bx0 + t, y); red(bx1 - t, y); }
  }
  return rgbPng(ow, oh, out);
}
