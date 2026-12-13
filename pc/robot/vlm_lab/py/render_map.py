# Draws the cell map around the robot for the model (scratch). Robot-centred: the camera looks UP the picture,
# so left in the camera picture is left here. spec JSON: map (file), robot {x,y,yaw}, size_m, px_per_cell,
# behind_m, shapes [{corners:[[x,y]..], label, rgb}], rays [{angle (rad, robot frame), rgb}], fov_deg, out
import json, sys, math
from PIL import Image, ImageDraw, ImageFont
spec = json.load(open(sys.argv[1])); m = json.load(open(spec["map"]))
CELL = 0.1; P = spec.get("px_per_cell", 16); size = spec.get("size_m", 3.0); behind = spec.get("behind_m", 0.5)
W = int(size / CELL * P); H = W; LEG = 230
r = spec["robot"]; rx, ry, ryaw = r["x"], r["y"], r["yaw"]
# colours: words the model knows
COL = {0: (200, 200, 200), 1: (0, 0, 0), 2: (255, 140, 0), 3: (150, 60, 200), 4: (255, 255, 255), 5: (225, 245, 225)}
cells = {}
def tilecols(t):
    return t["columns"]
for t in m["tiles"]:
    tx0, ty0 = t["tx"] * 20 - 10, t["ty"] * 20 - 10
    for ix in range(20):
        for iy in range(20):
            c = t["columns"][ix * 20 + iy]
            if c: cells[(tx0 + ix, ty0 + iy)] = c
w = m["window"]
for ix in range(w["cellsX"]):
    for iy in range(w["cellsY"]):
        cells[(w["originX"] + ix, w["originY"] + iy)] = w["columns"][ix * w["cellsY"] + iy]
# world -> picture: robot frame (forward = up, left = left), robot at bottom centre, behind_m below it
def to_px(x, y):
    dx, dy = x - rx, y - ry; c, s = math.cos(-ryaw), math.sin(-ryaw)
    fx, ly = c * dx - s * dy, s * dx + c * dy           # forward, left
    return (W / 2 - ly / CELL * P, H - (fx + behind) / CELL * P)
img = Image.new("RGB", (W, H + LEG), (255, 255, 255)); d = ImageDraw.Draw(img)
try: font = ImageFont.truetype("/System/Library/Fonts/Supplemental/Arial.ttf", 14); small = ImageFont.truetype("/System/Library/Fonts/Supplemental/Arial.ttf", 12); big = ImageFont.truetype("/System/Library/Fonts/Supplemental/Arial Bold.ttf", 18)
except Exception: font = small = big = ImageFont.load_default()
# draw each world cell as its rotated square
reach = size + 1
for (cx, cy), col in cells.items():
    xm, ym = (cx + 0.5) * CELL, (cy + 0.5) * CELL
    if math.hypot(xm - rx, ym - ry) > reach * 1.5: continue
    pts = [to_px(cx * CELL, cy * CELL), to_px((cx + 1) * CELL, cy * CELL), to_px((cx + 1) * CELL, (cy + 1) * CELL), to_px(cx * CELL, (cy + 1) * CELL)]
    d.polygon(pts, fill=COL.get(col, COL[0]))
d.rectangle([0, H, W, H + LEG], fill=(255, 255, 255))
# distance rings from the camera, every 50 cm, labelled
cam = to_px(rx + 0.025 * math.cos(ryaw), ry + 0.025 * math.sin(ryaw))
for k in range(1, int(size / 0.5) + 1):
    rr = k * 0.5 / CELL * P
    d.arc([cam[0] - rr, cam[1] - rr, cam[0] + rr, cam[1] + rr], 180, 360, fill=(70, 130, 230) if k % 2 == 0 else (160, 190, 240), width=1)
    d.text((cam[0] + 3, cam[1] - rr - 15), f"{k*50} cm", fill=(40, 90, 200), font=small)
fov = math.radians(spec.get("fov_deg", 46.0)) / 2
for a in (fov, -fov):
    d.line([cam, (cam[0] - math.sin(a) * 2000, cam[1] - math.cos(a) * 2000)], fill=(40, 90, 200), width=1)
for ray in spec.get("rays", []):
    a = ray["angle"]; d.line([cam, (cam[0] - math.sin(a) * 2000, cam[1] - math.cos(a) * 2000)], fill=tuple(ray["rgb"]), width=2)
for sh in spec.get("shapes", []):
    pts = [to_px(x, y) for x, y in sh["corners"]]
    d.polygon(pts, outline=tuple(sh["rgb"]), width=3)
    cxp = sum(p[0] for p in pts) / len(pts); cyp = sum(p[1] for p in pts) / len(pts)
    d.text((cxp - 6, cyp - 10), sh["label"], fill=tuple(sh["rgb"]), font=big, stroke_width=2, stroke_fill=(255, 255, 255))
# robot: 20 cm wide body, the camera at its front
p = to_px(rx, ry); d.ellipse([p[0] - 1.0 * P, p[1] - 1.0 * P, p[0] + 1.0 * P, p[1] + 1.0 * P], outline=(0, 150, 255), width=3)
d.polygon([(p[0], p[1] - 1.6 * P), (p[0] - 0.5 * P, p[1] - 0.8 * P), (p[0] + 0.5 * P, p[1] - 0.8 * P)], fill=(0, 150, 255))
# legend
y0 = H + 6
items = [((255, 255, 255), "white: floor seen free"), ((225, 245, 225), "pale green: free, floor not seen"), ((0, 0, 0), "black: something 3-13 cm up (blocks the robot)"),
         ((255, 140, 0), "orange: something 13-23 cm up only (e.g. a table edge)"), ((150, 60, 200), "purple: no floor (drop)"), ((200, 200, 200), "grey: not seen yet")]
for i, (c, t) in enumerate(items):
    x, y = 8, y0 + i * 20
    d.rectangle([x, y + 2, x + 14, y + 16], fill=c, outline=(0, 0, 0)); d.text((x + 20, y), t, fill=(0, 0, 0), font=small)
d.text((8, y0 + 124), "One square = 10 x 10 cm. Blue rings: distance from the camera, every 50 cm.", fill=(0, 0, 0), font=small)
d.text((8, y0 + 142), "Blue lines: the camera's view. The robot (blue circle) looks UP.", fill=(0, 0, 0), font=small)
d.text((8, y0 + 160), "Left here is left in the camera picture.", fill=(0, 0, 0), font=small)
if spec.get("note"): d.text((8, y0 + 180), spec["note"], fill=(0, 0, 0), font=small)
img.save(spec["out"])
