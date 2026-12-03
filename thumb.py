# -*- coding: utf-8 -*-
"""快速缩略：python thumb.py <in> <out> [width]"""
import sys
from PIL import Image

src, dst = sys.argv[1], sys.argv[2]
W = int(sys.argv[3]) if len(sys.argv) > 3 else 1400
im = Image.open(src).convert("RGB")
H = int(round(W * im.size[1] / im.size[0]))
im.resize((W, H), Image.LANCZOS).save(dst, quality=88)
print("saved", dst, (W, H))
