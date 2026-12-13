# A picture enlarged k times by nearest neighbour (vlm_lab/README.md, "Picture size"). args: in.png out.png k
import sys
from PIL import Image
im = Image.open(sys.argv[1]); k = float(sys.argv[3])
im.resize((round(im.width * k), round(im.height * k)), Image.NEAREST).save(sys.argv[2])
