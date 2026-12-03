# 定量核验：贴图窗位 vs 几何窗洞。
# 做法：在 Unity 半屏里自动找一列"竖向暗带最多"的立面像素，量暗带间距。
# 几何层高 3.83 m；若贴图相位正确，暗带间距应≈一层；若错半层，会出现≈半层的双影。
from PIL import Image
import numpy as np

PATH = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\r3_campus_switch\dual_art18.png"
a = np.asarray(Image.open(PATH).convert("RGB"), dtype=np.float32)
lum = 0.2126 * a[:, :, 0] + 0.7152 * a[:, :, 1] + 0.0722 * a[:, :, 2]

X0, X1 = 1850, 2900
Y0, Y1 = 600, 960


def valleys(prof, thr=150.0, min_sep=8):
    sm = np.convolve(prof, np.ones(3) / 3.0, mode="same")
    out = []
    for i in range(4, len(sm) - 4):
        if sm[i] < sm[i - 2] and sm[i] < sm[i + 2] and sm[i] < thr:
            if not out or i - out[-1] > min_sep:
                out.append(i)
            elif sm[i] < sm[out[-1]]:
                out[-1] = i
    return out, sm


best = None
for x in range(X0, X1, 4):
    prof = lum[Y0:Y1, x - 4:x + 5].mean(axis=1)
    vs, _ = valleys(prof)
    if best is None or len(vs) > len(best[1]):
        best = (x, vs, prof)

x, vs, prof = best
print("best facade column x=%d, dark valleys=%d" % (x, len(vs)))
print("valley y (abs): %s" % [Y0 + v for v in vs])

if len(vs) > 1:
    gaps = np.diff(vs)
    print("gaps(px): %s" % list(gaps))
    med = float(np.median(gaps))
    print("median gap = %.1f px" % med)

    # 用楼高把像素换算成米：这栋楼在画面里竖跨多少像素，就对应 25.6 m（GLB 实测 size.y）
    # 先取该列上"墙面到底部"的连续亮段近似楼体范围
    body = np.where(prof > 120)[0]
    span_px = float(body.max() - body.min()) if len(body) > 1 else 0.0
    print("facade vertical span ≈ %.0f px" % span_px)
    if span_px > 0:
        m_per_px = 25.6 / span_px
        print("scale ≈ %.4f m/px  (楼高 25.6 m 假设该列覆盖整栋)" % m_per_px)
        print("=> 实测层间距 ≈ %.2f m   (几何层高 3.83 m)" % (med * m_per_px))

    sm_v = np.convolve(prof, np.ones(3) / 3.0, mode="same")
    print("\nprofile (y, lum):")
    for i in range(0, len(sm_v), 3):
        bar = "#" * int(max(0, min(50, (sm_v[i] - 40) / 4.5)))
        print("%4d %6.1f %s" % (Y0 + i, sm_v[i], bar))
