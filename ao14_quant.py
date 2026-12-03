import numpy as np
from PIL import Image

B = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\r3_campus_switch"


def load(n):
    return np.asarray(Image.open(B + "\\" + n).convert("RGB"), dtype=np.float32).mean(axis=2)


on = load("ao14_on_a.png")
onb = load("ao14_on_b.png")
onc = load("ao14_on_c.png")
off = load("ao14_off.png")
st = load("ao14_strong.png")

h, w = on.shape
mask = np.ones((h, w), bool)
mask[0:480, 0:520] = False     # UDP 面板
mask[h - 60:, :] = False       # 任务栏
mask[:, 0:50] = False          # 边缘
m = mask

def stats(a, b, label):
    d = a[m] - b[m]
    print("\n%s" % label)
    print("  mean|diff| = %.3f   mean_signed = %.3f" % (np.abs(d).mean(), d.mean()))
    print("  darker(>0.5) = %.2f%%   brighter(<-0.5) = %.2f%%"
          % (100.0 * (d > 0.5).mean(), 100.0 * (d < -0.5).mean()))
    if d.max() > 0:
        print("  max dark = %.1f   p99 = %.1f" % (d.max(), np.percentile(d, 99)))
    # 按 b 的亮度分桶，看压暗是否集中在暗部
    edges = [0, 40, 80, 140, 200, 256]
    print("  bucket(by base lum) mean dark:")
    for i in range(len(edges) - 1):
        sel = (b[m] >= edges[i]) & (b[m] < edges[i + 1])
        if sel.sum() > 100:
            print("    %3d-%3d  n=%7d  mean_dark=%7.2f" % (edges[i], edges[i + 1], sel.sum(), d[sel].mean()))

stats(on, off, "on(8) - off   [noise floor check first]")
stats(onb, on, "on_b - on_a   [noise floor]")
stats(onc, on, "on_c - on_a   [return-to-on consistency]")
stats(st, off, "strong(14) - off")
stats(st, on, "strong(14) - on(8)")
stats(on, onb, "same-mode repeat")

# 排除面板后的有效像素数
print("\nvalid pixels = %d (%.1f%% of frame)" % (m.sum(), 100.0 * m.mean()))
print("frame = %dx%d" % (w, h))
