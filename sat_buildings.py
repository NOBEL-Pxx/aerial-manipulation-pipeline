# -*- coding: utf-8 -*-
"""把 USD 里各建筑 bbox 描到 Bing 正射图上并标注名字，肉眼判断对位。"""
import json
from pathlib import Path
import numpy as np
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

items = []
for prim in stage.Traverse():
    if not prim.IsA(UsdGeom.Mesh):
        continue
    nm = prim.GetName()
    if any(k in nm.lower() for k in ("road", "ground", "terrain", "grass", "tree", "mountain")):
        continue
    r = cache.ComputeWorldBound(prim).ComputeAlignedRange()
    if r.IsEmpty():
        continue
    mn, mx = r.GetMin(), r.GetMax()
    sx, sy = mx[0] - mn[0], mx[1] - mn[1]
    if sx < 12 and sy < 12:
        continue
    items.append((nm, mn[0], mn[1], mx[0], mx[1], sx, sy, mx[2] - mn[2]))

items.sort(key=lambda t: -(t[5] * t[6]))
print("labelled buildings:", len(items))
for it in items[:20]:
    print("  %-46s %.1f x %.1f m  h=%.1f" % (it[0][:46], it[5], it[6], it[7]))

im = Image.open(OUT / "yuzhong_sat_z18.png").convert("RGB")
d = ImageDraw.Draw(im)
try:
    fnt = ImageFont.truetype("C:/Windows/Fonts/msyh.ttc", 15)
except Exception:
    fnt = ImageFont.load_default()

for nm, gx0, gy0, gx1, gy1, sx, sy, h in items[:26]:
    u0 = (gx0 + UX - X0) / (X1 - X0) * W
    u1 = (gx1 + UX - X0) / (X1 - X0) * W
    v0 = (1.0 - (gy1 + UZ - Z0) / (Z1 - Z0)) * H
    v1 = (1.0 - (gy0 + UZ - Z0) / (Z1 - Z0)) * H
    d.rectangle([u0, v0, u1, v1], outline=(255, 30, 30), width=2)
    label = nm.split("___")[-1][:12]
    d.text((u0 + 2, v0 - 17), label, fill=(255, 255, 0), font=fnt)

im.save(OUT / "sat_buildings.png")
im.thumbnail((1500, 1500))
im.save(OUT / "sat_buildings_thumb.png")
print("size", Image.open(OUT / "sat_buildings_thumb.png").size)
