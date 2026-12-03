import numpy as np
from PIL import Image

B = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\r3_campus_switch"


def load(n):
    return np.asarray(Image.open(B + "\\" + n).convert("RGB"), dtype=np.float32).mean(axis=2)


on = load("ao15_on_a.png")
onb = load("ao15_on_b.png")
onc = load("ao15_on_c.png")
off = load("ao15_off.png")
st = load("ao15_strong.png")

h, w = on.shape
mask = np.ones((h, w), bool)
mask[0:480, 0:520] = False
mask[h - 60:, :] = False
mask[:, 0:50] = False
m = mask

# 天空区：画面右上，避开面板与楼
sky = np.zeros((h, w), bool)
sky[60:430, 700:1690] = True


def stats(on_, off_, label, sel=None):
    s = m if sel is None else (m & sel)
    d = off_[s] - on_[s]          # 正值 = SSAO 把画面压暗
    print("\n%s  (n=%d)" % (label, s.sum()))
    print("  mean|diff| = %.3f   mean_dim = %+.3f" % (np.abs(d).mean(), d.mean()))
    print("  dimmed>0.5 = %.2f%%   lifted>0.5 = %.2f%%"
          % (100.0 * (d > 0.5).mean(), 100.0 * (d < -0.5).mean()))
    if d.max() > 0:
        print("  max dim = %.1f   p99 = %.1f" % (d.max(), np.percentile(d, 99)))


stats(onb, on, "noise floor: on_b vs on_a")
stats(onc, on, "return-to-on: on_c vs on_a")
stats(on, off, "on(8) vs off")
stats(st, off, "strong(14) vs off")
stats(st, on, "strong(14) vs on(8)")
stats(on, off, "on(8) vs off  [SKY REGION ONLY]", sky)

# 分桶（以 off 的亮度为基准，只看 SSAO 压暗量）
edges = [0, 40, 80, 140, 200, 256]
d_all = off[m] - on[m]
b_all = off[m]
print("\nbuckets by off-luminance:")
for i in range(len(edges) - 1):
    s = (b_all >= edges[i]) & (b_all < edges[i + 1])
    if s.sum() > 100:
        print("  %3d-%3d n=%7d  mean_dim=%+7.2f" % (edges[i], edges[i + 1], s.sum(), d_all[s].mean()))

print("\nvalid pixels = %d (%.1f%%)  frame=%dx%d" % (m.sum(), 100.0 * m.mean(), w, h))
