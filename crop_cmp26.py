# 生成两张人工对比图 + 更干净的草地 ROI 指标：
#   1) ground_cmp_26.png : ao15 与 px26 的地面同区并排（验证三角斑）
#   2) facade_zoom_26.png: px26 主楼立面 2x（验证玻璃分格缝是否真出现）
import os
import numpy as np
from PIL import Image

DIR = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\r3_campus_switch"


def load(n):
    return Image.open(os.path.join(DIR, n)).convert("RGB")


def lum_arr(img):
    a = np.asarray(img, dtype=np.float32)
    return 0.2126 * a[:, :, 0] + 0.7152 * a[:, :, 1] + 0.0722 * a[:, :, 2]


GROUND_ROI = (980, 1330, 250, 760)      # 左侧纯草地，避开树、路灯、道路
FACADE_ROI = (500, 760, 330, 820)

a15 = load("ao15_on_a.png")
a26 = load("px26_on_a.png")

# ---- 1. 地面并排 ----
y0, y1, x0, x1 = GROUND_ROI
ga = a15.crop((x0, y0, x1, y1)).resize(((x1 - x0) * 2, (y1 - y0) * 2), Image.NEAREST)
gb = a26.crop((x0, y0, x1, y1)).resize(((x1 - x0) * 2, (y1 - y0) * 2), Image.NEAREST)
w, h = ga.size
canvas = Image.new("RGB", (w * 2 + 8, h), (20, 20, 20))
canvas.paste(ga, (0, 0))
canvas.paste(gb, (w + 8, 0))
canvas.save(os.path.join(DIR, "ground_cmp_26.png"))

# ---- 2. 立面放大 ----
fy0, fy1, fx0, fx1 = FACADE_ROI
fa = a26.crop((fx0, fy0, fx1, fy1)).resize(((fx1 - fx0) * 2, (fy1 - fy0) * 2), Image.LANCZOS)
fa.save(os.path.join(DIR, "facade_zoom_26.png"))

# ---- 3. 纯草地 tile 指标（64px 块）----
def grain(name):
    L = lum_arr(load(name))
    patch = L[y0:y1, x0:x1]
    t = 64
    ny, nx = patch.shape[0] // t, patch.shape[1] // t
    tiles = patch[:ny * t, :nx * t].reshape(ny, t, nx, t).mean(axis=(1, 3))
    dx = np.abs(np.diff(tiles, axis=1)).mean()
    dy = np.abs(np.diff(tiles, axis=0)).mean()
    print("%-14s tiles=%dx%d mean=%.1f  jump dx=%.2f dy=%.2f  std=%.2f"
          % (name, nx, ny, tiles.mean(), dx, dy, tiles.std()))
    return tiles


print("--- pure grass ROI (64px tiles, %d..%d / %d..%d) ---" % (y0, y1, x0, x1))
t15 = grain("ao15_on_a.png")
t26 = grain("px26_on_a.png")
print("tile-by-tile max |delta| between builds: %.2f" % np.abs(t15 - t26).max())
print("saved ground_cmp_26.png / facade_zoom_26.png")
