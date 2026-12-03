# -*- coding: utf-8 -*-
"""GLB 建筑 footprint 边缘 vs 影像边缘密度：受限范围互相关，求整体平移。
两种独立特征各算一次，一致才采纳。
"""
import json
import numpy as np
from pathlib import Path
from PIL import Image, ImageFilter
from pxr import Usd, UsdGeom

BASE = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划")
OUT = BASE / "results" / "r3_satellite"
USD = r"C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat\campus\lzu_yuzhong_v3.usd"
meta = json.loads((OUT / "yuzhong_sat_meta.json").read_text(encoding="utf-8"))
X0, Z0, X1, Z1 = meta["world_x0"], meta["world_z0"], meta["world_x1"], meta["world_z1"]
W, H = meta["px_w"], meta["px_h"]
UX, UZ = 179.6, 541.75

stage = Usd.Stage.Open(USD)
cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])

mask = np.zeros((H, W), dtype=np.uint8)
n = 0
for prim in stage.Traverse():
    if not prim.IsA(UsdGeom.Mesh):
        continue
    nm = prim.GetName().lower()
    if any(k in nm for k in ("road", "ground", "terrain", "grass", "tree", "mountain", "lamps", "green", "sports", "water")):
        continue
    r = cache.ComputeWorldBound(prim).ComputeAlignedRange()
    if r.IsEmpty():
        continue
    mn, mx = r.GetMin(), r.GetMax()
    if (mx[0] - mn[0]) < 8 or (mx[1] - mn[1]) < 8 or (mx[2] - mn[2]) < 3:
        continue
    u0 = int((mn[0] + UX - X0) / (X1 - X0) * W); u1 = int((mx[0] + UX - X0) / (X1 - X0) * W)
    v0 = int((1.0 - (mx[1] + UZ - Z0) / (Z1 - Z0)) * H); v1 = int((1.0 - (mn[1] + UZ - Z0) / (Z1 - Z0)) * H)
    u0, u1 = max(0, u0), min(W - 1, u1)
    v0, v1 = max(0, v0), min(H - 1, v1)
    if u1 <= u0 or v1 <= v0:
        continue
    mask[v0:v1, u0:u1] = 1
    n += 1
print("building rects", n, "filled px", int(mask.sum()))

mim = Image.fromarray((mask * 255))
edge_g = np.asarray(mim.filter(ImageFilter.FIND_EDGES)).astype(np.float32)
edge_g = (edge_g > 20).astype(np.float32)

sat = Image.open(OUT / "yuzhong_sat_z18.png").convert("L")
edge_i = np.asarray(sat.filter(ImageFilter.GaussianBlur(1.0)).filter(ImageFilter.FIND_EDGES)).astype(np.float32)
edge_i = (edge_i > 18).astype(np.float32)
edge_i = np.asarray(Image.fromarray((edge_i * 255).astype(np.uint8)).filter(ImageFilter.MaxFilter(3))).astype(np.float32) / 255.0
print("edge px  glb=%d  img=%d" % (int(edge_g.sum()), int(edge_i.sum())))


def xcorr(a, b):
    A = np.fft.rfft2(a - a.mean(), s=a.shape)
    B = np.fft.rfft2(b - b.mean(), s=a.shape)
    c = np.fft.irfft2(A * np.conj(B), s=a.shape)
    c /= (a.std() * b.std() * a.size + 1e-9)
    return c


a = edge_g[::2, ::2]; b = edge_i[::2, ::2]
c = xcorr(a, b)
# 限制搜索 ±500 m => ±250 px(2x)
rad = 250
cy, cx = a.shape[0] // 2, a.shape[1] // 2
win = c[cy - rad:cy + rad, cx - rad:cx + rad]
iy, ix = np.unravel_index(np.argmax(win), win.shape)
dy = iy - rad; dx = ix - rad
peak = win.max()
print("edge-feature peak %.3f at dx=%d dy=%d (2x) => (%.0f, %.0f) m" % (peak, dx, dy, dx * 2, dy * 2))

# 第二个特征：建筑 rect 密度（模糊后）vs 影像低饱和亮块
dens_g = np.asarray(Image.fromarray((mask * 255)).filter(ImageFilter.GaussianBlur(12))).astype(np.float32)
rgb = np.asarray(Image.open(OUT / "yuzhong_sat_z18.png").convert("RGB")).astype(np.float32) / 255.0
mx = rgb.max(2); mn = rgb.min(2)
s = np.where(mx > 0, (mx - mn) / np.maximum(mx, 1e-6), 0)
dens_i = ((s < 0.30) & (rgb.mean(2) > 0.40)).astype(np.float32)
dens_i = np.asarray(Image.fromarray((dens_i * 255).astype(np.uint8))).astype(np.float32)
from PIL import ImageFilter
dens_i = np.asarray(Image.fromarray(dens_i.astype(np.uint8)).filter(ImageFilter.GaussianBlur(12))).astype(np.float32)

c2 = xcorr(dens_g[::2, ::2], dens_i[::2, ::2])
win2 = c2[cy - rad:cy + rad, cx - rad:cx + rad]
iy2, ix2 = np.unravel_index(np.argmax(win2), win2.shape)
dy2 = iy2 - rad; dx2 = ix2 - rad
print("density-feature peak %.3f at dx=%d dy=%d (2x) => (%.0f, %.0f) m" % (win2.max(), dx2, dy2, dx2 * 2, dy2 * 2))

# 叠加图：GLB 边缘按求得的平移画到影像上
best_dx, best_dy = (dx, dy) if peak >= win2.max() else (dx2, dy2)
print("choose (dx,dy)=(%d,%d) => shift GLB by (%.0f m east, %.0f m north)" % (best_dx, best_dy, best_dx * 2, -best_dy * 2))

sh = np.zeros_like(edge_g)
sy, sx = best_dy * 2, best_dx * 2
y0s, y1s = max(0, sy), min(H, H + sy)
x0s, x1s = max(0, sx), min(W, W + sx)
sh[y0s:y1s, x0s:x1s] = edge_g[y0s - sy:y1s - sy, x0s - sx:x1s - sx]
ov = np.asarray(Image.open(OUT / "yuzhong_sat_z18.png").convert("RGB")).copy()
ov[sh > 0] = (255, 20, 20)
im = Image.fromarray(ov)
im.thumbnail((1400, 1400))
im.save(OUT / "sat_registered_check.png")
print("saved sat_registered_check.png")
