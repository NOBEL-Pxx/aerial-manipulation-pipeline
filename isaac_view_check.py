# 判断 Isaac 视口是否真的静止在固定相机上（无人机在动的话 follow 视角会变）
import os
import numpy as np
from PIL import Image

DIR = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\r3_campus_switch"
a = np.asarray(Image.open(os.path.join(DIR, "isaac_view30.png")).convert("RGB")).astype(np.int16)
b = np.asarray(Image.open(os.path.join(DIR, "isaac_view31.png")).convert("RGB")).astype(np.int16)
print("size", a.shape, b.shape)

# 视口大致区域（按 2520x1286 原图，目视约 x 224-1757 / y 105-945）
roi = (105, 945, 224, 1757)
ra = a[roi[0]:roi[1], roi[2]:roi[3]]
rb = b[roi[0]:roi[1], roi[2]:roi[3]]
d = np.abs(ra - rb).max(axis=2)
print("viewport roi mean |diff| = %.3f   >8 px ratio = %.3f%%" % (d.mean(), (d > 8).mean() * 100))
print("roi brightness mean %.1f" % ra.mean())

# 找出 letterbox 黑边：逐行平均亮度
rows = ra.mean(axis=(1, 2))
nz = np.where(rows > 25)[0]
print("content rows in roi: %d..%d (h=%d)" % (nz[0], nz[-1], nz[-1] - nz[0] + 1))
cols = ra.mean(axis=(0, 2))
nzc = np.where(cols > 25)[0]
print("content cols in roi: %d..%d (w=%d)" % (nzc[0], nzc[-1], nzc[-1] - nzc[0] + 1))

img = Image.fromarray(ra.astype(np.uint8))
img.crop((nzc[0], nz[0], nzc[-1] + 1, nz[-1] + 1)).save(os.path.join(DIR, "isaac_view30_crop.png"))
print("crop saved -> isaac_view30_crop.png")
