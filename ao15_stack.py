import numpy as np
from PIL import Image, ImageDraw

B = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\r3_campus_switch"
box = (330, 620, 1130, 980)   # 楼体与楼底阴影

names = ["ao15_off.png", "ao15_on_a.png", "ao15_strong.png"]
labels = ["off (透传)", "on  radiusPx=10 refZ=260", "strong  intensity=14"]

imgs = [Image.open(B + "\\" + n).convert("RGB").crop(box) for n in names]
w, h = imgs[0].size
canvas = Image.new("RGB", (w * 3 + 16, h + 26), (18, 18, 18))
d = ImageDraw.Draw(canvas)
for i, im in enumerate(imgs):
    canvas.paste(im, (i * (w + 8), 26))
    d.text((i * (w + 8) + 4, 8), labels[i], fill=(240, 240, 240))
canvas.save(B + "\\ssao_stack_ao15.png")
print("saved", canvas.size)

# 地面三角斑：同一区域在 off 里的方差，判断它是烘焙还是 SSAO
off = np.asarray(Image.open(B + "\\ao15_off.png").convert("RGB"), dtype=np.float32)[700:1100, 60:1650]
on = np.asarray(Image.open(B + "\\ao15_on_a.png").convert("RGB"), dtype=np.float32)[700:1100, 60:1650]
print("ground patch off: mean=%.1f std=%.1f" % (off.mean(), off.std()))
print("ground patch on : mean=%.1f std=%.1f" % (on.mean(), on.std()))
print("ground patch diff mean=%.2f" % (off.mean() - on.mean()))
