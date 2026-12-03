import numpy as np
from PIL import Image, ImageDraw

DIR = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\r3_campus_switch"

def detect(path):
    im = Image.open(path).convert("RGB")
    g = np.array(im.convert("L")).astype(np.int16)
    H, W = g.shape
    # 视口在 Stage 面板左侧；先找左侧黑色边界的右缘
    dark_cols = (g[:, :].mean(axis=0) < 8)
    # 从左往右，第一个非黑列
    x0 = 0
    while x0 < W and dark_cols[x0]:
        x0 += 1
    x1 = W - 1
    while x1 > 0 and dark_cols[x1]:
        x1 -= 1
    # 行：从顶部向下找第一个非黑行
    y0 = 0
    while y0 < H and g[y0, x0:x1].mean() < 8:
        y0 += 1
    y1 = H - 1
    while y1 > 0 and g[y1, x0:x1].mean() < 8:
        y1 -= 1
    return im, (x0, y0, x1, y1)

im, box = detect(DIR + r"\isaac_view42.png")
print("auto box", box, "size", (box[2]-box[0]+1, box[3]-box[1]+1))

# 精确框：从图内网格判断（Stage 面板在右侧 ~ x>1740），视口右缘约 1635
cand = (224, 75, 1635, 0)
w = cand[2] - cand[0]
h = int(round(w / 1.755))
box2 = (cand[0], cand[1], cand[0] + w, cand[1] + h)
print("forced", box2, "aspect", w / h)

vp = im.crop(box2)
vp.save(DIR + r"\isaac_campus_view39.png")
print("isaac viewport saved", vp.size)

u = Image.open(DIR + r"\px30_campus.png").convert("RGB")
TW = 900
r_i = vp.resize((TW, int(round(TW * vp.size[1] / vp.size[0])),), Image.LANCZOS)
r_u = u.resize((TW, int(round(TW * u.size[1] / u.size[0])),), Image.LANCZOS)
gap = 14
Hmax = max(r_i.size[1], r_u.size[1])
canvas = Image.new("RGB", (TW * 2 + gap, Hmax + 26), (18, 18, 18))
canvas.paste(r_i, (0, 26))
canvas.paste(r_u, (TW + gap, 26))
d = ImageDraw.Draw(canvas)
d.text((6, 8), "Isaac  CampusView  (vFOV 43.1 / aspect 1.755)", fill=(240, 210, 120))
d.text((TW + gap + 6, 8), "Unity  campus  (vFOV 43.13 / aspect 1.755)", fill=(120, 210, 240))
for k in (0.4, 0.5, 0.6):
    x1 = TW * k
    d.line([(x1, 26), (x1, 26 + Hmax)], fill=(255, 60, 60), width=1)
    d.line([(TW + gap + x1, 26), (TW + gap + x1, 26 + Hmax)], fill=(255, 60, 60), width=1)
canvas.save(DIR + r"\dual_win39.png")
print("dual saved", canvas.size)
