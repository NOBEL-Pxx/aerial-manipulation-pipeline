# 验证线索：Unity 的坐标映射 (x,z,y) 行列式为负，等于整体镜像。
# 若把 Isaac 画面水平翻转后与 Unity 并排，同名地物应落在同一水平位置。
import os
import numpy as np
from PIL import Image, ImageDraw

DIR = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_campus_switch"
DIR = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\r3_campus_switch"

full = np.asarray(Image.open(os.path.join(DIR, "isaac_view34.png")).convert("RGB")).astype(np.int16)
win = (90, 960, 200, 1750)
sub = full[win[0]:win[1], win[2]:win[3]]
mask = sub.max(axis=2) > 100
rows = np.where(mask.mean(axis=1) > 0.75)[0]
cols = np.where(mask.mean(axis=0) > 0.75)[0]
y0, y1 = win[0] + rows[0], win[0] + rows[-1] + 1
x0, x1 = win[2] + cols[0], win[2] + cols[-1] + 1
iv = Image.fromarray(full[y0:y1, x0:x1].astype(np.uint8))
print("isaac viewport", iv.size)
ivf = iv.transpose(Image.FLIP_LEFT_RIGHT)

W = 900
i2 = ivf.resize((W, int(ivf.height * W / ivf.width), ), Image.LANCZOS)
uni = Image.open(os.path.join(DIR, "px27_on.png")).convert("RGB")
u2 = uni.resize((W, int(uni.height * W / uni.width)), Image.LANCZOS)
H = max(i2.height, u2.height)

canvas = Image.new("RGB", (W * 2 + 12, H), (22, 22, 22))
canvas.paste(i2, (0, (H - i2.height) // 2))
canvas.paste(u2, (W + 12, (H - u2.height) // 2))
d = ImageDraw.Draw(canvas)
# 天山堂按相机参数算出的预期水平位置：Isaac 40%，Unity 60%（镜像后 Isaac 也在 60%）
for cx, label in ((int(W * 0.60), "isaac-flipped x=60%"), (int(W * 2 + 12 - W * 0.40), "unity x=60%")):
    d.line([(cx, 0), (cx, H)], fill=(255, 40, 40), width=2)
canvas.save(os.path.join(DIR, "dual_win34_flip.png"))
print("saved dual_win34_flip.png", canvas.size)
