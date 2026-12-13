import sys
from PIL import Image, ImageDraw
src, out, a, b = sys.argv[1], sys.argv[2], int(sys.argv[3]), int(sys.argv[4])
n = list(range(a, b+1)); cols = 8; rows = (len(n)+cols-1)//cols
sheet = Image.new("L", (cols*164, rows*134), 0); d = ImageDraw.Draw(sheet)
for i, k in enumerate(n):
    try: im = Image.open(f"{src}/{k}.png").convert("L")
    except Exception: continue
    x, y = (i%cols)*164, (i//cols)*134
    sheet.paste(im, (x+2, y+12)); d.text((x+4, y), str(k), fill=255)
sheet.save(out)
