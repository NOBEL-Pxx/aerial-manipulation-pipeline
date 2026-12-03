# -*- coding: utf-8 -*-
"""自动检测 Isaac 视口在整窗截图里的精确边界（视口是亮色渲染区，UI 是深色）。"""
import numpy as np
from PIL import Image, ImageDraw
import os

DIR = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\r3_campus_switch"
im = Image.open(os.path.join(DIR, "isaac_view43.png")).convert("RGB")
g = np.asarray(im.convert("L")).astype(np.int16)
H, W = g.shape
print("full", W, H)

colw = (g > 60).mean(axis=0)      # 每列亮像素占比
roww = (g > 60).mean(axis=1)
cols = np.where(colw > 0.35)[0]
rows = np.where(roww > 0.35)[0]
print("cols %d..%d  rows %d..%d" % (cols[0], cols[-1], rows[0], rows[-1]))

# 视口 = 最大连续亮块；用中段行/列确认
x0, x1 = int(cols[0]), int(cols[-1])
y0, y1 = int(rows[0]), int(rows[-1])
# 底部有 Content/Console 亮色面板，用"该行在 x0..x1 内 60% 以上是亮的"再收紧
prof = [(y, (g[y, x0:x1 + 1] > 60).mean()) for y in range(y0, y1 + 1)]
light = [y for y, r in prof if r > 0.75]
y0 = light[0]; y1 = light[-1]
print("viewport box (%d,%d)-(%d,%d)  %dx%d aspect %.3f" % (x0, y0, x1, y1, x1 - x0 + 1, y1 - y0 + 1, (x1 - x0 + 1) / (y1 - y0 + 1)))

vp = im.crop((x0, y0, x1 + 1, y1 + 1))
vp.save(os.path.join(DIR, "isaac_view43_vp.png"))
print("saved isaac_view43_vp.png", vp.size)

vis = im.copy()
d = ImageDraw.Draw(vis)
d.rectangle([x0, y0, x1, y1], outline=(0, 255, 0), width=3)
vis.resize((1200, int(round(1200 * H / W))), Image.LANCZOS).save(os.path.join(DIR, "isaac_view43_box.png"))
print("saved isaac_view43_box.png")
