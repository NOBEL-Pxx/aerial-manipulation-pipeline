# -*- coding: utf-8 -*-
"""4 锚点 vs 真实卫星影像：把 4 栋楼的世界坐标投到已对齐的 Bing 影像上，看是否压住真实楼体。
影像口径：world_x0=-1520 / world_z0=-900 / 1 m/px / 2660x1700，py = z - (-900) 反向。
"""
from PIL import Image, ImageDraw
import os

DIR = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\r3_satellite"
IMG = os.path.join(DIR, "yuzhong_sat_aligned.png")
X0, Z0, MPP = -1520.0, -900.0, 1.0
W, H = 2660, 1700

# Unity 世界坐标（USD + 平移）；同一套坐标同时供 Isaac 与 Unity 使用
A = [
    ("A1 tianshan 天山堂", (288.7, -4.65)),
    ("A2 kunlun 昆仑堂图书馆", (-16.4, -116.25)),
    ("A3 museum 校史馆", (-84.2, -235.25)),
    ("A4 wenshao 闻韶楼", (676.4, -373.35)),
]


def to_px(x, z):
    return ((x - X0) / MPP, (z - Z0) / MPP)


im = Image.open(IMG).convert("RGB")
d = ImageDraw.Draw(im)
for name, (x, z) in A:
    px, py = to_px(x, z)
    print("%-24s -> px=(%.0f,%.0f)" % (name, px, py))
    d.line([(px - 26, py), (px + 26, py)], fill=(255, 30, 30), width=3)
    d.line([(px, py - 26), (px, py + 26)], fill=(255, 30, 30), width=3)
    d.ellipse([px - 6, py - 6, px + 6, py + 6], outline=(255, 220, 0), width=2)
    d.text((px + 30, py - 10), name, fill=(255, 255, 0))

im.save(os.path.join(DIR, "anchor4_satellite.png"))

# 4 个局部特写（每栋楼一带 420x420，放大 2x）
for i, (name, (x, z)) in enumerate(A, 1):
    px, py = to_px(x, z)
    box = (max(0, int(px - 210)), max(0, int(py - 210)), min(W, int(px + 210)), min(H, int(py + 210)))
    crop = im.crop(box).resize((840, 840), Image.LANCZOS)
    crop.save(os.path.join(DIR, "anchor4_sat_%d.png" % i))
print("saved anchor4_satellite.png + anchor4_sat_1..4.png")
