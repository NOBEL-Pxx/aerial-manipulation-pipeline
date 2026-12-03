# -*- coding: utf-8 -*-
"""按候选平移量把 GLB 建筑 footprint 叠到影像上，输出对比图供目视裁决。"""
import json
import numpy as np
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont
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
rects = []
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
    rects.append((mn[0] + UX, mn[1] + UZ, mx[0] + UX, mx[1] + UZ))
print("rects", len(rects))

sat = Image.open(OUT / "yuzhong_sat_z18.png").convert("RGB")

CANDS = [(0, 0, "no-shift"), (416, -488, "dens_416_-488"), (222, -472, "edge_222_-472")]
try:
    fnt = ImageFont.truetype("C:/Windows/Fonts/msyh.ttc", 26)
except Exception:
    fnt = ImageFont.load_default()

tiles = []
for dx, dy, tag in CANDS:
    im = sat.copy()
    d = ImageDraw.Draw(im)
    for x0, z0, x1, z1 in rects:
        u0 = (x0 + dx - X0) / (X1 - X0) * W
        u1 = (x1 + dx - X0) / (X1 - X0) * W
        v0 = (1.0 - (z1 + dy - Z0) / (Z1 - Z0)) * H
        v1 = (1.0 - (z0 + dy - Z0) / (Z1 - Z0)) * H
        d.rectangle([u0, v0, u1, v1], outline=(0, 255, 60), width=2)
    d.text((12, 12), tag, fill=(255, 255, 0), font=fnt)
    im.thumbnail((900, 900))
    tiles.append(im)

wsum = sum(t.width for t in tiles) + 10 * (len(tiles) - 1)
hmax = max(t.height for t in tiles)
sheet = Image.new("RGB", (wsum, hmax), (20, 20, 20))
x = 0
for t in tiles:
    sheet.paste(t, (x, 0))
    x += t.width + 10
sheet.save(OUT / "sat_shift_compare.png")
print("saved", sheet.size)
