# 立面近景：主楼在整图下半部（y≈620-940），之前裁到的是屋顶和远景。
import os
from PIL import Image

DIR = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\r3_campus_switch"
a26 = Image.open(os.path.join(DIR, "px26_on_a.png")).convert("RGB")
a15 = Image.open(os.path.join(DIR, "ao15_on_a.png")).convert("RGB")

ROI = (620, 940, 306, 1020)
box = (ROI[3], ROI[0], ROI[4], ROI[1])

fa = a26.crop(box)
fb = a15.crop(box)
fa = fa.resize((fa.width * 2, fa.height * 2), Image.LANCZOS)
fb = fb.resize((fb.width * 2, fb.height * 2), Image.LANCZOS)
fa.save(os.path.join(DIR, "facade_zoom_26.png"))

# 新旧立面并排（同区），看分格缝与窗带差别
w, h = fa.size
canvas = Image.new("RGB", (w * 2 + 8, h), (20, 20, 20))
canvas.paste(fb, (0, 0))
canvas.paste(fa, (w + 8, 0))
canvas.save(os.path.join(DIR, "facade_cmp_26.png"))
print("facade ROI px:", box, "-> zoom", fa.size)
