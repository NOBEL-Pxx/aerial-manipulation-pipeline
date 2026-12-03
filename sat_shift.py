# -*- coding: utf-8 -*-
"""GLB 道路点云 vs Bing 影像道路：FFT 互相关求整体平移 (dx,dy)，单位米。"""
import json
import numpy as np
from pathlib import Path
from PIL import Image
from pxr import Usd, UsdGeom

BASE = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划")
OUT = BASE / "results" / "r3_satellite"
USD = r"C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat\campus\lzu_yuzhong_v3.usd"
meta = json.loads((OUT / "yuzhong_sat_meta.json").read_text(encoding="utf-8"))
X0, Z0, X1, Z1 = meta["world_x0"], meta["world_z0"], meta["world_x1"], meta["world_z1"]
W, H = meta["px_w"], meta["px_h"]
UX, UZ = 179.6, 541.75

# ---- GLB 道路/地面 mask ----
stage = Usd.Stage.Open(USD)
acc = np.zeros((H, W), dtype=np.float32)
for prim in stage.Traverse():
    if not prim.IsA(UsdGeom.Mesh):
        continue
    nm = prim.GetName().lower()
    if not any(k in nm for k in ("road", "ground", "terrain")):
        continue
    p = UsdGeom.Mesh(prim).GetPointsAttr().Get()
    if not p:
        continue
    arr = np.array([[v[0] + UX, v[1] + UZ] for v in p], dtype=np.float64)
    u = (arr[:, 0] - X0) / (X1 - X0) * W
    v = (1.0 - (arr[:, 1] - Z0) / (Z1 - Z0)) * H
    ui = u.astype(np.int32); vi = v.astype(np.int32)
    ok = (ui >= 0) & (ui < W) & (vi >= 0) & (vi < H)
    acc[vi[ok], ui[ok]] = 1.0
glb = acc
print("glb mask px", int(glb.sum()))

# 膨胀一点，容错
from PIL import ImageFilter
gim = Image.fromarray((glb * 255).astype(np.uint8)).filter(ImageFilter.MaxFilter(9))
glb = (np.asarray(gim) > 30).astype(np.float32)

# ---- 影像道路 mask：低饱和 + 中高亮 ----
sat = Image.open(OUT / "yuzhong_sat_z18.png").convert("RGB")
rgb = np.asarray(sat).astype(np.float32) / 255.0
mx = rgb.max(2); mn = rgb.min(2)
sat_r = np.where(mx > 0, (mx - mn) / np.maximum(mx, 1e-6), 0)
val = rgb.mean(2)
img = ((sat_r < 0.22) & (val > 0.42) & (val < 0.88)).astype(np.float32)
print("image road-ish px", int(img.sum()))

# ---- 归一化互相关（FFT） ----
def ncc(a, b):
    A = np.fft.rfft2(a - a.mean())
    B = np.fft.rfft2(b - b.mean())
    c = np.fft.irfft2(A * np.conj(B), s=a.shape)
    c /= (a.std() * b.std() * a.size)
    return c

# 下采样 2x 提速
a = glb[::2, ::2]; b = img[::2, ::2]
c = ncc(a, b)
idx = np.unravel_index(np.argmax(c), c.shape)
dy, dx = idx
if dy > a.shape[0] // 2: dy -= a.shape[0]
if dx > a.shape[1] // 2: dx -= a.shape[1]
# 说明: c = irfft(A*conj(B))，峰值位置 = b 相对 a 的位移 = (b 需平移多少才能对齐 a)
print("peak %.3f at (dy,dx)=(%d,%d) px(2x) => (%.1f, %.1f) m" % (c.max(), dy, dx, dx * 2, dy * 2))
print("GLB 需平移 (dEast, dNorth) = (%.1f, %.1f) m 才能与影像对齐" % (dx * 2, -dy * 2))

# 取前 5 峰看是否唯一
flat = np.argsort(c.ravel())[-6:][::-1]
for f in flat:
    yy, xx = np.unravel_index(f, c.shape)
    print("  cand (%.3f) dy=%d dx=%d" % (c.ravel()[f], yy, xx))
