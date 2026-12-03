# 验收图：两侧水平 FOV 都是 70.19°，按同宽缩放后按角度线性对齐。
# 参考线 x=40% 是天山堂中心按相机参数投影出来的水平位置（两边独立算出，都是 40%）。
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
iv.save(os.path.join(DIR, "isaac_campus_view34.png"))
print("isaac viewport", iv.size, "aspect %.2f" % (iv.width / iv.height))

W = 900
i2 = iv.resize((W, int(iv.height * W / iv.width)), Image.LANCZOS)
uni = Image.open(os.path.join(DIR, "px27_on.png")).convert("RGB")
u2 = uni.resize((W, int(uni.height * W / uni.width)), Image.LANCZOS)
H = max(i2.height, u2.height) + 26
canvas = Image.new("RGB", (W * 2 + 14, H), (20, 20, 20))
canvas.paste(i2, (0, 26 + (H - 26 - i2.height) // 2))
canvas.paste(u2, (W + 14, 26 + (H - 26 - u2.height) // 2))
d = ImageDraw.Draw(canvas)
d.text((6, 8), "ISAAC  CampusView  hFOV 70.19  vFOV ~43", fill=(235, 235, 235))
d.text((W + 20, 8), "UNITY  preset campus  hFOV 70.16  vFOV 60", fill=(235, 235, 235))
for xoff in (0, W + 14):
    cx = xoff + int(W * 0.40)
    d.line([(cx, 26), (cx, H)], fill=(255, 60, 60), width=2)
canvas.save(os.path.join(DIR, "dual_win34.png"))
print("dual_win34.png", canvas.size)
