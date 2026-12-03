# px26 量化：口径与 ao15 一致（d = off - on，正值 = 压暗）。
# 另外给地面"三角斑"一个可比的指标：把地面 ROI 切成 32px tile，
# 统计 tile 平均亮度在相邻 tile 之间的跳变（三角斑越大、跳变越猛）。
import os
import numpy as np
from PIL import Image

DIR = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\r3_campus_switch"


def load(name):
    return np.asarray(Image.open(os.path.join(DIR, name)).convert("RGB"), dtype=np.float32)


def lum(a):
    return 0.2126 * a[:, :, 0] + 0.7152 * a[:, :, 1] + 0.0722 * a[:, :, 2]


def mask_like(ref):
    h, w = ref.shape[:2]
    m = np.ones((h, w), dtype=bool)
    m[0:400, 0:500] = False        # 左上 UDP/HMI 面板
    m[h - 60:, :] = False          # 任务栏
    m[:, 0:50] = False             # 边缘
    return m


def compare(a_name, b_name, label):
    a = lum(load(a_name))
    b = lum(load(b_name))
    m = mask_like(a)
    d = b - a                       # b=off, a=on -> 正值代表 off 比 on 亮，即 on 压暗
    dv = d[m]
    print("%-24s mean=%.3f  dim>0.5=%.2f%%  p99=%.1f  max=%.1f"
          % (label, dv.mean(), 100.0 * (dv > 0.5).mean(),
             np.percentile(dv, 99), dv.max()))
    return dv


def sky_check(on_name, off_name):
    on = lum(load(on_name)); off = lum(load(off_name))
    d = (off - on)[0:380, 500:1716]
    print("sky  on-off mean=%.3f  dim>0.5=%.2f%%" % (d.mean(), 100.0 * (d > 0.5).mean()))


def ground_grain(name, roi, tag):
    L = lum(load(name))
    y0, y1, x0, x1 = roi
    patch = L[y0:y1, x0:x1]
    t = 32
    ny, nx = patch.shape[0] // t, patch.shape[1] // t
    tiles = patch[:ny * t, :nx * t].reshape(ny, t, nx, t).mean(axis=(1, 3))
    dx = np.abs(np.diff(tiles, axis=1)).mean()
    dy = np.abs(np.diff(tiles, axis=0)).mean()
    print("%-22s tiles=%dx%d  meanLum=%.1f  tileJump dx=%.2f dy=%.2f"
          % (tag, nx, ny, tiles.mean(), dx, dy))


print("=== px26 (buildplayer23: flatten ground + pane seams + IGN jitter) ===")
compare("px26_on_a.png", "px26_off.png", "on(8) - off")
compare("px26_on_a.png", "px26_on_c.png", "on_c - on_a (noise floor)")
compare("px26_on_a.png", "px26_strong.png", "strong(14) - on(8)")
sky_check("px26_on_a.png", "px26_off.png")

ROI = (880, 1360, 420, 1560)
print("\n--- ground triangle blotch metric (same ROI both builds) ---")
ground_grain("px26_on_a.png", ROI, "px26_on_a")
ground_grain("ao15_on_a.png", ROI, "ao15_on_a (baseline)")
ground_grain("px26_off.png", ROI, "px26_off")
ground_grain("ao15_off.png", ROI, "ao15_off (baseline)")

print("\n--- buckets (on vs off) ---")
on = lum(load("px26_on_a.png")); off = lum(load("px26_off.png"))
m = mask_like(on)
d = (off - on)[m]; base = off[m]
for lo, hi in [(0, 40), (40, 80), (80, 140), (140, 200), (200, 256)]:
    sel = (base >= lo) & (base < hi)
    if sel.sum() < 100:
        continue
    print("  base %3d-%3d  n=%8d  dim=%+.2f" % (lo, hi, sel.sum(), d[sel].mean()))
