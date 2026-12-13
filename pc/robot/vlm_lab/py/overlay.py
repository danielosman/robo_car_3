# Draws boxes on a camera picture (scratch). args: in.png out.png scale crop(0/1) boxes-json
# boxes: [{bbox:[y1,x1,y2,x2] 0-1000, rgb:[r,g,b], label}]; crop: zoom to the union of boxes with a margin.
import sys, json
from PIL import Image, ImageDraw, ImageFont
src, out, scale, crop, boxes = sys.argv[1], sys.argv[2], int(sys.argv[3]), int(sys.argv[4]), json.loads(sys.argv[5])
im = Image.open(src).convert("RGB"); W, H = im.size
x0, y0, x1, y1 = 0, 0, W, H
if crop:
    ys = [b["bbox"][0] for b in boxes] + [b["bbox"][2] for b in boxes]; xs = [b["bbox"][1] for b in boxes] + [b["bbox"][3] for b in boxes]
    bx0, bx1, by0, by1 = min(xs) / 1000 * W, max(xs) / 1000 * W, min(ys) / 1000 * H, max(ys) / 1000 * H
    mx, my = max(8, (bx1 - bx0) * 0.35), max(8, (by1 - by0) * 0.35)
    x0, x1, y0, y1 = max(0, int(bx0 - mx)), min(W, int(bx1 + mx + 1)), max(0, int(by0 - my)), min(H, int(by1 + my + 1))
    im = im.crop((x0, y0, x1, y1))
cw, ch = im.size
k = scale if not crop else max(1, int(640 / max(cw, ch * 4 / 3)))
im = im.resize((cw * k, ch * k), Image.BICUBIC); d = ImageDraw.Draw(im)
font = ImageFont.truetype("/System/Library/Fonts/Supplemental/Arial Bold.ttf", 16)
for b in boxes:
    y_1, x_1, y_2, x_2 = b["bbox"]
    p = lambda x, y: ((x / 1000 * W - x0) * k, (y / 1000 * H - y0) * k)
    a, c = p(x_1, y_1), p(x_2, y_2)
    d.rectangle([a, c], outline=tuple(b.get("rgb", [255, 0, 0])), width=2 if k > 1 else 1)
    if b.get("label"): d.text((a[0] + 3, a[1] + 2), b["label"], fill=tuple(b.get("rgb", [255, 0, 0])), font=font, stroke_width=2, stroke_fill=(0, 0, 0))
im.save(out)
# the crop's window in 0-1000 of the full picture, for mapping answers back
print(json.dumps({"x0": x0 / W * 1000, "x1": x1 / W * 1000, "y0": y0 / H * 1000, "y1": y1 / H * 1000, "w": im.size[0], "h": im.size[1]}))
