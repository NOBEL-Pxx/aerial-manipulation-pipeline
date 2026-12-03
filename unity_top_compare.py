# -*- coding: utf-8 -*-
"""把 Unity top 档的视锥范围从卫星正射图裁出来，与 Unity 截图并排，量化错位。"""
from pathlib import Path
from PIL import Image, ImageDraw

OUT = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\r3_satellite")
SAT = Image.open(OUT / "yuzhong_sat_aligned.png").convert("RGB")
W, H = SAT.size
X0, X1 = -1520.0, 1140.0
Z0, Z1 = -900.0, 800.0

# Unity top 档：eye=(239.7,619.8,-130.6) 垂直俯视，vFOV 43.13，aspect 1.755
CX, CZ, EYE_H = 239.7, -130.6, 619.8
import math
half_h = EYE_H * math.tan(math.radians(43.13 / 2.0))
half_w = half_h * 1.755
x0, x1 = CX - half_w, CX + half_w
z0, z1 = CZ - half_h, CZ + half_h
print(f"cone x[{x0:.1f},{x1:.1f}] z[{z0:.1f},{z1:.1f}]  {2*half_w:.0f} x {2*half_h:.0f} m")

u0 = (x0 - X0) / (X1 - X0) * W
u1 = (x1 - X0) / (X1 - X0) * W
v0 = (1.0 - (z1 - Z0) / (Z1 - Z0)) * H
v1 = (1.0 - (z0 - Z0) / (Z1 - Z0)) * H
crop = SAT.crop((int(u0), int(v0), int(u1), int(v1))).resize((1724, 1002), Image.LANCZOS)
crop.save(OUT / "unity_top_ref.png")

shot = Image.open(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\r3_campus_switch\sat_run3_top.png").convert("RGB")
shot = shot.resize((1724, 1002), Image.LANCZOS)

cmp = Image.new("RGB", (1724, 1002 * 2 + 16), (20, 20, 20))
cmp.paste(crop, (0, 0))
cmp.paste(shot, (0, 1002 + 16))
d = ImageDraw.Draw(cmp)
d.text((8, 8), "AERIAL, same cone", fill=(255, 255, 0))
d.text((8, 1002 + 24), "UNITY top preset", fill=(255, 255, 0))
cmp.thumbnail((1400, 1800))
cmp.save(OUT / "unity_top_cmp.png")
print("saved", cmp.size)
