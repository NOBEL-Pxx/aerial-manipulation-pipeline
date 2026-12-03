# -*- coding: utf-8 -*-
"""proto_selfcal.py -- 自校准评分（离线开发，用原冻结参考模型，不改模型只改评分规则）

动机：原型一（上下文增广）证明全局线性参考模型的跨配置偏差**无法用简单上下文列消除**
（ridge 选中 1e-6，验证 normal 分数反升至 2.5-6.2，属阈值通胀而非修复）。
方案：保留 healthy_reference.npz 冻结参考模型，创新评分改为**逐 episode 自校准**：
  score_t = RMS_t / baseline，baseline = median(RMS[60:240])（1-4s 健康段中位）。
  这直接消除"整段抬升"型误报（3507 中位 2.03 的常量偏移被自己的基线除掉），
  而故障后 RMS 相对自身健康基线仍爆炸（100-1000×）。
rho 同法：score_t = rho_t / median(rho[60:240])。
纪律：只用 train/validation 开发；test 分数仅诊断打印；原版 rho/innovation 冻结对照。
"""
import os
import json
import numpy as np

V2 = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\health_labeled_v2"
SPLITS = json.load(open(os.path.join(V2, "protocol.json"), encoding="utf-8"))["splits"]
CASES = ["normal", "gain080", "gain060"]
B0, B1 = 60, 240          # 基线窗 1-4s
ELIG = B1                 # 分数有效起点（帧）


def load(split, seed):
    p = os.path.join(V2, split, "seed_%d" % seed)
    return np.load(os.path.join(p, "corpus.npz")), json.load(open(os.path.join(p, "schema.json"), encoding="utf-8"))


def y_value(z, case):
    return z[case + "_post"][:, [3, 4, 5, 9, 10, 11]] - z[case + "_pre"][:, [3, 4, 5, 9, 10, 11]]


def innovation_raw(z, case, ref):
    W, mu, sd, ys, error_sd = ref
    fx = np.c_[(z[case + "_features"] - mu) / sd, np.ones(len(z[case + "_features"]))]
    err = ((fx @ W) * ys - y_value(z, case)) / error_sd
    inst = np.mean(err ** 2, axis=1)
    n = len(inst)
    rms = np.full(n, np.nan)
    if n >= 60:
        rms[59:] = np.sqrt(np.convolve(inst, np.ones(60) / 60, mode="valid"))
    return rms


def selfcal(rms):
    base = np.nanmedian(rms[B0:B1])
    out = np.full_like(rms, np.nan)
    if np.isfinite(base) and base > 0:
        out = rms / base
    out[:ELIG] = np.nan
    return out


def rho_raw(split, seed, case):
    p = os.path.join(V2, split, "seed_%d" % seed, case + "_scores.npz")
    return np.load(p)["rho"]


def main():
    ref = np.load(os.path.join(V2, "healthy_reference.npz"))
    ref = (ref["W"], ref["mu"], ref["sd"], ref["ys"], ref["error_sd"])
    print("### 验证 normal 自校准创新分数（阈值候选）")
    val_peaks = []
    for s in SPLITS["validation"]:
        z, _ = load("validation", s)
        sc = selfcal(innovation_raw(z, "normal", ref))
        val_peaks.append(float(np.nanmax(sc)))
        print("  val %d normal: p50=%.3f p99=%.3f max=%.3f" % (
            s, np.nanpercentile(sc, 50), np.nanpercentile(sc, 99), np.nanmax(sc)))
    thr_inn = max(val_peaks)
    print("### 创新阈值候选 = %.4f" % thr_inn)

    print("### 验证 fault 自校准创新（故障后 10s，应远高于阈值）")
    for s in SPLITS["validation"]:
        for case in ["gain080", "gain060"]:
            z, _ = load("validation", s)
            sc = selfcal(innovation_raw(z, case, ref))
            print("  val %d %s: post10s p50=%.3f max=%.3f" % (
                s, case, np.nanpercentile(sc[600:], 50), np.nanmax(sc[600:])))

    print("### 验证 normal 自校准 rho（阈值候选）")
    val_rho = []
    for s in SPLITS["validation"]:
        r = rho_raw("validation", s, "normal")
        sc = selfcal(r)
        val_rho.append(float(np.nanmax(sc)))
        print("  val %d normal rho: p50=%.3f p99=%.3f max=%.3f" % (
            s, np.nanpercentile(sc, 50), np.nanpercentile(sc, 99), np.nanmax(sc)))
    thr_rho = max(val_rho)
    print("### rho 阈值候选 = %.4f" % thr_rho)

    print("### 验证 fault 自校准 rho（故障后 10s）")
    for s in SPLITS["validation"]:
        for case in ["gain080", "gain060"]:
            sc = selfcal(rho_raw("validation", s, case))
            print("  val %d %s rho: post10s p50=%.3f max=%.3f" % (
                s, case, np.nanpercentile(sc[600:], 50), np.nanmax(sc[600:])))

    print("### 诊断：test normal（不参与拟合）")
    for s in SPLITS["test"]:
        z, _ = load("test", s)
        sci = selfcal(innovation_raw(z, "normal", ref))
        scr = selfcal(rho_raw("test", s, "normal"))
        print("  test %d: 创新 max=%.3f %s | rho max=%.3f %s" % (
            s, np.nanmax(sci), "<阈OK" if np.nanmax(sci) < thr_inn else ">阈!",
            np.nanmax(scr), "<阈OK" if np.nanmax(scr) < thr_rho else ">阈!"))
    print("### DONE")


if __name__ == "__main__":
    main()
