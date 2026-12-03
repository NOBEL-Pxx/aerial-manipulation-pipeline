# -*- coding: utf-8 -*-
"""把 USD 里 road/ground/terrain 网格顶点投到 Bing 正射图上，验证 GLB 与影像是否同一套地面。"""
import json, sys
from pathlib import Path
import numpy as np
from PIL import Image
from pxr import Usd, UsdGeom, Gf

BASE = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划")
OUT = BASE / "results" / "r3_satellite"
USD = r"C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat\campus\lzu_yuzhong_v3.usd"
meta = json.loads((OUT / "yuzhong_sat_meta.json").read_text(encoding="utf-8"))
X0, Z0, X1, Z1 = meta["world_x0"], meta["world_z0"], meta["world_x1"], meta["world_z1"]
W, H = meta["px_w"], meta["px_h"]
UX, UZ = 179.6, 541.75

stage = Usd.Stage.Open(USD)
cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])

pts = []
names = {}
for prim in stage.Traverse():
    if not prim.IsA(UsdGeom.Mesh):
        continue
    nm = prim.GetName()
    low = nm.lower()
    if not any(k in low for k in ("road", "terrain", "ground", "grass")):
        continue
    m = UsdGeom.Mesh(prim)
    p = m.GetPointsAttr().Get()
    if not p:
        continue
    n = len(p)
    names[nm] = n
    arr = np.array([[v[0], v[1]] for v in p], dtype=np.float64)
    step = max(1, n // 20000)
    pts.append(arr[::step])

print("ground meshes:", {k: v for k, v in names.items()})
if pts:
    P = np.concatenate(pts, axis=0)
    # USD -> ENU(Unity world)：x + UX, y + UZ
    u = ((P[:, 0] + UX) - X0) / (X1 - X0) * W
    v = (1.0 - ((P[:, 1] + UZ) - Z0) / (Z1 - Z0)) * H
    print("samples", len(P), "px range u[%.0f,%.0f] v[%.0f,%.0f]" % (u.min(), u.max(), v.min(), v.max()))

    sat = np.asarray(Image.open(OUT / "yuzhong_sat_z18.png").convert("RGB"))
    ov = sat.copy()
    ok = (u >= 0) & (u < W) & (v >= 0) & (v < H)
    ui = u[ok].astype(np.int32); vi = v[ok].astype(np.int32)
    ov[vi, ui] = (255, 30, 30)
    im = Image.fromarray(ov)
    im.thumbnail((1400, 1400))
    im.save(OUT / "sat_gate_full.png")

    # 天山堂一带 crop：USD center (109.1, -546.4)
    tx = (109.1 + UX - X0) / (X1 - X0) * W
    tz = (1.0 - (-546.4 + UZ - Z0) / (Z1 - Z0)) * H
    box = (int(tx - 320), int(tz - 320), int(tx + 320), int(tz + 320))
    Image.fromarray(ov).crop(box).resize((1100, 1100), Image.LANCZOS).save(OUT / "sat_gate_tianshan.png")
    print("saved sat_gate_full.png / sat_gate_tianshan.png")
