# -*- coding: utf-8 -*-
"""同机位 A/B 叠图：Unity(abs view) vs Isaac(CampusView)，各自裁成纯视口后 50% 混合。"""
from PIL import Image, ImageDraw, ImageChops
import numpy as np
import os

DIR = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\r3_campus_switch"
U = os.path.join(DIR, "unity_view_isaac_cam.png")     # 1724x1002 客户区（Unity 渲染 + HUD）
I = os.path.join(DIR, "isaac_view43.png")             # Isaac 整窗
BOX_I = (224, 75, 1637, 891)                          # Isaac 视口裁剪框

W = 1200
u = Image.open(U).convert("RGB")
i = Image.open(I).convert("RGB").crop(BOX_I)

r_u = u.resize((W, int(round(W * u.size[1] / u.size[0])), ), Image.LANCZOS)
r_i = i.resize((W, int(round(W * i.size[1] / i.size[0])), ), Image.LANCZOS)
H = min(r_u.size[1], r_i.size[1])
r_u = r_u.crop((0, 0, W, H))
r_i = r_i.crop((0, 0, W, H))

blend = Image.blend(r_i, r_u, 0.5)
blend.save(os.path.join(DIR, "view_blend_1.png"))

a = np.asarray(r_i).astype(np.int16)
b = np.asarray(r_u).astype(np.int16)
d = np.abs(a - b).max(axis=2)
print("mean |diff| = %.1f  >16 ratio = %.1f%%" % (d.mean(), (d > 16).mean() * 100))
Image.fromarray((255 - np.clip(d * 3, 0, 255)).astype(np.uint8)).save(os.path.join(DIR, "view_diff_1.png"))

# 并排
gap = 12
canvas = Image.new("RGB", (W * 2 + gap, H + 24), (18, 18, 18))
canvas.paste(r_i, (0, 24))
canvas.paste(r_u, (W + gap, 24))
dr = ImageDraw.Draw(canvas)
dr.text((6, 6), "Isaac CampusView (hFOV 70.19 / aspect 1.732)", fill=(240, 210, 120))
dr.text((W + gap + 6, 6), "Unity abs view (hFOV 69.48 / aspect 1.721)", fill=(120, 210, 240))
canvas.save(os.path.join(DIR, "view_pair_1.png"))
print("saved view_blend_1 / view_diff_1 / view_pair_1", (W, H))
