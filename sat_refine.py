# -*- coding: utf-8 -*-
"""1) 在 (416,-488) 附近精修 GLB<->影像 平移量；2) 按校正量重切一张与 GLB 对齐的正射图。"""
import json, math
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
LON0, LAT0 = 104.152, 35.9435
MPD = 111320.0
COS0 = math.cos(math.radians(LAT0))

stage = Usd.Stage.Open(USD)
cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
mask = np.zeros((H, W), dtype=np.uint8)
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
    if (mx[0] - mn[0]) < 10 or (mx[1] - mn[1]) < 10:
        continue
    u0 = max(0, int((mn[0] + UX - X0) / (X1 - X0) * W)); u1 = min(W - 1, int((mx[0] + UX - X0) / (X1 - X0) * W))
    v0 = max(0, int((1.0 - (mx[1] + UZ - Z0) / (Z1 - Z0)) * H)); v1 = min(H - 1, int((1.0 - (mn[1] + UZ - Z0) / (Z1 - Z0)) * H))
    if u1 > u0 and v1 > v0:
        mask[v0:v1, u0:u1] = 1

edge_g = (np.asarray(Image.fromarray(mask * 255).filter(ImageFilter.FIND_EDGES)).astype(np.float32) > 20).astype(np.float32)
sat_L = Image.open(OUT / "yuzhong_sat_z18.png").convert("L")
edge_i = np.asarray(sat_L.filter(ImageFilter.GaussianBlur(1.0)).filter(ImageFilter.FIND_EDGES)).astype(np.float32)
edge_i = np.asarray(Image.fromarray((edge_i > 18).astype(np.uint8) * 255).filter(ImageFilter.MaxFilter(3)).convert("L")).astype(np.float32) / 255.0

a = edge_g[::2, ::2]; b = edge_i[::2, ::2]
A = np.fft.rfft2(a - a.mean(), s=a.shape); B = np.fft.rfft2(b - b.mean(), s=a.shape)
c = np.fft.irfft2(A * np.conj(B), s=a.shape)
c /= (a.std() * b.std() * a.size + 1e-9)

# 在 (208,244) 附近 ±40(2x) 搜索
cy, cx = a.shape[0] // 2, a.shape[1] // 2
base_y, base_x = 244, 208
best = None
for dy in range(base_y - 40, base_y + 41):
    for dx in range(base_x - 40, base_x + 41):
        v = c[(cy + dy) % c.shape[0], (cx + dx) % c.shape[1]]
        if best is None or v > best[0]:
            best = (v, dx, dy)
print("refine peak %.4f at dx=%d dy=%d (2x) => (%.1f, %.1f) m" % (best[0], best[1], best[2], best[1] * 2, -best[2] * 2))

SHIFT_E = best[1] * 2.0     # GLB world x 需 +SHIFT_E 才落到影像真实位置
SHIFT_N = -best[2] * 2.0    # GLB world z 需 +SHIFT_N

# ---- 重切：采样时用 (x+SHIFT_E, z+SHIFT_N) 查经纬度 ----
mosaic = np.asarray(Image.open(OUT / "mosaic_z18.jpg").convert("RGB")).astype(np.float32)
MX_H, MX_W = mosaic.shape[:2]
ZOOM = 18
N = 1 << ZOOM
tx0, ty0 = meta["tiles"]["x"][0], meta["tiles"]["y"][0]

xs = X0 + (np.arange(W) + 0.5) * (X1 - X0) / W
zs = Z1 - (np.arange(H) + 0.5) * (Z1 - Z0) / H
lon = LON0 + (xs + SHIFT_E - UX) / (MPD * COS0)
lat = LAT0 + (zs + SHIFT_N - UZ) / MPD
mx = (lon + 180.0) / 360.0
my = (1.0 - np.log(np.tan(np.radians(lat)) + 1.0 / np.cos(np.radians(lat))) / np.pi) / 2.0
colpx = (mx * N - tx0) * 256.0
rowpx = (my * N - ty0) * 256.0
c0 = np.clip(np.floor(colpx).astype(np.int32), 0, MX_W - 1)
c1 = np.clip(c0 + 1, 0, MX_W - 1)
cxw = np.clip(colpx - c0, 0, 1)[:, None]
r0 = np.clip(np.floor(rowpx).astype(np.int32), 0, MX_H - 1)
r1 = np.clip(r0 + 1, 0, MX_H - 1)
ryw = np.clip(rowpx - r0, 0, 1)

out = np.zeros((H, W, 3), dtype=np.float32)
for i in range(H):
    ra, rb = int(r0[i]), int(r1[i])
    p = mosaic[ra][c0] * (1 - cxw) + mosaic[ra][c1] * cxw
    q = mosaic[rb][c0] * (1 - cxw) + mosaic[rb][c1] * cxw
    out[i] = p * (1 - ryw[i]) + q * ryw[i]

img = Image.fromarray(np.clip(out, 0, 255).astype(np.uint8))
img.save(OUT / "yuzhong_sat_aligned.png")
print("aligned", img.size, (OUT / "yuzhong_sat_aligned.png").stat().st_size)

m2 = dict(meta)
m2["aligned_to_glb"] = {"shift_east_m": SHIFT_E, "shift_north_m": SHIFT_N,
                        "peak": float(best[0]), "note": "sampling offset applied; world_* unchanged"}
m2["file"] = "yuzhong_sat_aligned.png"
(OUT / "yuzhong_sat_aligned_meta.json").write_text(json.dumps(m2, ensure_ascii=False, indent=2), encoding="utf-8")
print(json.dumps(m2["aligned_to_glb"], ensure_ascii=False))
