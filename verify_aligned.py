# -*- coding: utf-8 -*-
"""复核 yuzhong_sat_aligned.png：建筑 footprint 不施加任何平移，直接叠加。"""
import json
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont
from pxr import Usd, UsdGeom

BASE = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划")
OUT = BASE / "results" / "r3_satellite"
USD = r"C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat\campus\lzu_yuzhong_v3.usd"
meta = json.loads((OUT / "yuzhong_sat_aligned_meta.json").read_text(encoding="utf-8"))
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
    if any(k in nm.lower() for k in ("road", "ground", "terrain", "grass", "tree", "mountain", "lamps", "green", "sports", "water")):
        continue
    r = cache.ComputeWorldBound(prim).ComputeAlignedRange()
    if r.IsEmpty():
        continue
    mn, mx = r.GetMin(), r.GetMax()
    if (mx[0] - mn[0]) < 10 or (mx[1] - mn[1]) < 10:
        continue
    items.append((nm, mn[0] + UX, mn[1] + UZ, mx[0] + UX, mx[1] + UZ, mx[0] - mn[0], mx[1] - mn[1]))

items.sort(key=lambda t: -(t[5] * t[6]))
im = Image.open(OUT / "yuzhong_sat_aligned.png").convert("RGB")
d = ImageDraw.Draw(im)
try:
    fnt = ImageFont.truetype("C:/Windows/Fonts/msyh.ttc", 15)
except Exception:
    fnt = ImageFont.load_default()
for nm, x0, z0, x1, z1, sx, sy in items[:26]:
    u0 = (x0 - X0) / (X1 - X0) * W; u1 = (x1 - X0) / (X1 - X0) * W
    v0 = (1.0 - (z1 - Z0) / (Z1 - Z0)) * H; v1 = (1.0 - (z0 - Z0) / (Z1 - Z0)) * H
    d.rectangle([u0, v0, u1, v1], outline=(0, 255, 60), width=2)
    d.text((u0 + 2, v0 - 16), nm.split("___")[-1][:12], fill=(255, 255, 0), font=fnt)

# 天山堂局部 1:1 crop
tx, tz = 288.7, -4.6
cu = (tx - X0) / (X1 - X0) * W; cv = (1.0 - (tz - Z0) / (Z1 - Z0)) * H
box = (int(cu - 260), int(cv - 260), int(cu + 260), int(cv + 260))
im.crop(box).resize((1040, 1040), Image.LANCZOS).save(OUT / "aligned_tianshan.png")

im.thumbnail((1500, 1500))
im.save(OUT / "aligned_check_thumb.png")
print("ok", im.size)
