# 精确定位 Isaac 视口渲染区（排除纯黑 letterbox / UI 面板），再与 Unity campus 档并排
import os
import numpy as np
from PIL import Image

DIR = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\r3_campus_switch"
full = np.asarray(Image.open(os.path.join(DIR, "isaac_view32.png")).convert("RGB")).astype(np.int16)
print("full", full.shape)

win = (90, 960, 200, 1700)          # y0,y1,x0,x1 搜索窗
sub = full[win[0]:win[1], win[2]:win[3]]
bright = sub.max(axis=2)
mask = bright > 14                  # 纯黑 letterbox < 14

rows = mask.mean(axis=1)
cols = mask.mean(axis=0)
r_ok = np.where(rows > 0.55)[0]
c_ok = np.where(cols > 0.55)[0]
print("rows %d..%d  cols %d..%d" % (r_ok[0], r_ok[-1], c_ok[0], c_ok[-1]))

y0, y1 = win[0] + r_ok[0], win[0] + r_ok[-1] + 1
x0, x1 = win[2] + c_ok[0], win[2] + c_ok[-1] + 1
print("viewport rect = (%d,%d)-(%d,%d)  %dx%d  aspect=%.3f" % (x0, y0, x1, y1, x1 - x0, y1 - y0, (x1 - x0) / (y1 - y0)))

v = Image.fromarray(full[y0:y1, x0:x1].astype(np.uint8))
v.save(os.path.join(DIR, "isaac_campus_view32.png"))
print("saved isaac_campus_view32.png", v.size)

# 与 Unity 的 campus 档并排（各自按高度归一，保持自身比例）
uni = Image.open(os.path.join(DIR, "px26_on_a.png")).convert("RGB")
H = 800
iv = v.resize((int(v.width * H / v.height), H), Image.LANCZOS)
uv = uni.resize((int(uni.width * H / uni.height), H), Image.LANCZOS)
gap = 10
canvas = Image.new("RGB", (iv.width + uv.width + gap, H), (24, 24, 24))
canvas.paste(iv, (0, 0))
canvas.paste(uv, (iv.width + gap, 0))
canvas.save(os.path.join(DIR, "dual_win32.png"))
print("saved dual_win32.png", canvas.size)
