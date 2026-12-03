"""A/B 量化：比较 SSAO on / off / strong 三档，排除会跳动的 UI 面板。"""
import sys
import numpy as np
from PIL import Image

BASE = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\r3_campus_switch"


def load(name):
    img = Image.open(f"{BASE}\\{name}.png").convert("RGB")
    return np.asarray(img, dtype=np.float64)


def mask_for(shape):
    h, w, _ = shape
    m = np.ones((h, w), dtype=bool)
    # 左上两块信息面板：seq/frame/包数 每帧都在变，不排除会污染差值
    m[0:480, 0:520] = False
    # 底部状态栏（时间、温度在动）
    m[h - 60:, :] = False
    # 窗口标题栏
    m[0:50, :] = False
    return m


def stats(a, b, m, label):
    a_l = a[m]
    b_l = b[m]
    lum_a = a_l.mean(axis=1)
    lum_b = b_l.mean(axis=1)
    d = np.abs(lum_a - lum_b)
    darker = (lum_b - lum_a) > 0.5          # b 比 a 暗 = 被 AO 压暗
    out = {
        "label": label,
        "mean_abs": float(d.mean()),
        "p99_abs": float(np.percentile(d, 99)),
        "max_abs": float(d.max()),
        "darker_pct": float(darker.mean() * 100.0),
        "max_dark": float((lum_a - lum_b).max()),
        "mean_signed": float((lum_a - lum_b).mean()),
    }
    # 按"原图亮度"分桶看压暗分布
    bins = [(0, 40), (40, 80), (80, 140), (140, 200), (200, 256)]
    bl = []
    for lo, hi in bins:
        sel = (lum_a >= lo) & (lum_a < hi)
        n = int(sel.sum())
        v = float((lum_a[sel] - lum_b[sel]).mean()) if n > 0 else 0.0
        bl.append((f"{lo}-{hi}", n, v))
    return out, bl


def main():
    on1 = load("ao11_on_a")
    on2 = load("ao11_on_b")
    off = load("ao11_off")
    strong = load("ao11_strong")
    m = mask_for(on1.shape)
    print("masked pixels: %d / %d" % (int(m.sum()), m.size))

    # 同一档连拍两张，差值即"画面自身抖动"的基线
    base, _ = stats(on1, on2, m, "on_a vs on_b (noise floor)")
    print("\n=== 噪声底（同档连拍）===")
    print("  mean |diff| = %.3f   darker %.1f%%   max %.1f" % (base["mean_abs"], base["darker_pct"], base["max_abs"]))

    for name, img in (("on(intensity=4)", on1), ("off(passthrough)", off), ("strong(intensity=7)", strong)):
        s, bl = stats(on1, img, m, name)
        print("\n=== vs %s ===" % name)
        print("  mean |diff| = %.2f   99%% = %.1f   max = %.1f" % (s["mean_abs"], s["p99_abs"], s["max_abs"]))
        print("  darker %.1f%%   max dark %.1f   mean signed %.2f" % (s["darker_pct"], s["max_dark"], s["mean_signed"]))
        print("  亮度分桶（原亮度区间 -> 平均压暗级数）：")
        for lab, n, v in bl:
            print("    %-9s n=%-7d %+.2f" % (lab, n, v))


if __name__ == "__main__":
    main()
