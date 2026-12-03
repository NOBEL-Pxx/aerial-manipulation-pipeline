# -*- coding: utf-8 -*-
"""proto_conditioned.py -- 条件化健康参考模型（离线开发）

假设（交接中列为待验证）：创新分数的 3507/3508 系统性误报来自参考模型的
**跨配置偏差**——单全局线性映射无法适应不同臂位形/高度。
方案：参考模型特征中增加"当前臂目标 + 参考 p/v"作为上下文（与 Codex FIR 的
上下文线性回归同构），其余评分结构（60 帧 RMS、阈值规则）不变。

纪律：
  - 拟合只用 train；ridge 选择与阈值只用 validation normal；
  - test 分数仅作诊断打印（3506-3511 已是"已看过"的开发证据，不参与拟合，
    最终复核用全新 seed）；
  - 原 rho/innovation 保持冻结对照。
"""
import os
import json
import numpy as np

V2 = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\health_labeled_v2"
SPLITS = json.load(open(os.path.join(V2, "protocol.json"), encoding="utf-8"))["splits"]
CASES = ["normal", "gain080", "gain060"]
# 与原版 analyze 相同的状态/输入尺度（用于 VARX；此处仅保持约定一致性）
SS = np.array([.01] * 3 + [.1] * 3 + [.05] * 3 + [.2] * 3)


def load(split, seed):
    p = os.path.join(V2, split, "seed_%d" % seed)
    return np.load(os.path.join(p, "corpus.npz")), json.load(open(os.path.join(p, "schema.json"), encoding="utf-8"))


def y_value(z, case):
    return z[case + "_post"][:, [3, 4, 5, 9, 10, 11]] - z[case + "_pre"][:, [3, 4, 5, 9, 10, 11]]


def build_XY(z, case, mu_f, sd_f, mu_c, sd_c):
    """特征 + 上下文（当前臂目标5 + 参考p3 + 参考v3）标准化 + 偏置"""
    f = z[case + "_features"]
    c = z[case + "_input"][:, 0:11]
    fx = np.c_[(f - mu_f) / sd_f, (c - mu_c) / sd_c, np.ones(len(f))]
    return fx


def rolling_rms(inst, w=60):
    n = len(inst)
    out = np.full(n, np.nan)
    if n >= w:
        out[w - 1:] = np.sqrt(np.convolve(inst, np.ones(w) / w, mode="valid"))
    return out


def main():
    # 训练拟合：目标与尺度沿用原版约定
    X = []
    Y = []
    for s in SPLITS["train"]:
        z, _ = load("train", s)
        X.append(z["normal_features"])
        Y.append(y_value(z, "normal"))
    X = np.concatenate(X)
    Y = np.concatenate(Y)
    mu_f = X.mean(0)
    sd_f = X.std(0).clip(1e-8)
    ys = Y.std(0).clip(1e-6)
    # 上下文（输入前 11 列：臂目标5+参考p3+v3）的标准化尺度，仅用训练正常数据
    C_all = []
    for s in SPLITS["train"]:
        z, _ = load("train", s)
        C_all.append(z["normal_input"][:, 0:11])
    C_all = np.concatenate(C_all)
    mu_c = C_all.mean(0)
    sd_c = C_all.std(0).clip(1e-8)

    def train_features(z, case):
        return build_XY(z, case, mu_f, sd_f, mu_c, sd_c)

    tx = train_features  # helper
    TX = np.concatenate([build_XY(load("train", s)[0], "normal", mu_f, sd_f, mu_c, sd_c)
                         for s in SPLITS["train"]])
    TY = np.concatenate([y_value(load("train", s)[0], "normal") / ys for s in SPLITS["train"]])

    candidates = []
    for ridge in [1e-6, 1e-4, .01, .1, .3, 1.0]:
        W = np.linalg.solve(TX.T @ TX + ridge * len(TX) * np.eye(TX.shape[1]), TX.T @ TY)
        errors = []
        for s in SPLITS["validation"]:
            z, _ = load("validation", s)
            vx = build_XY(z, "normal", mu_f, sd_f, mu_c, sd_c)
            errors.append(np.mean((vx @ W - y_value(z, "normal") / ys) ** 2))
        candidates.append((float(np.mean(errors)), ridge, W))
    _, ridge, W = min(candidates, key=lambda r: r[0])
    error_sd = ((TX @ W) * ys - np.concatenate([y_value(load("train", s)[0], "normal")
                                                for s in SPLITS["train"]])).std(0).clip(1e-6)
    print("### ridge 选中 =", ridge)
    print("### 验证 normal 条件化创新分数（每例 max/p99/p50，阈值候选 = 三例 max 的最大值）")
    val_peaks = []
    for s in SPLITS["validation"]:
        z, _ = load("validation", s)
        fx = build_XY(z, "normal", mu_f, sd_f, mu_c, sd_c)
        err = ((fx @ W) * ys - y_value(z, "normal")) / error_sd
        inst = np.mean(err ** 2, axis=1)
        sc = rolling_rms(inst)
        val_peaks.append(float(np.nanmax(sc)))
        print("  val %d normal: p50=%.3f p99=%.3f max=%.3f" % (
            s, np.nanpercentile(sc, 50), np.nanpercentile(sc, 99), np.nanmax(sc)))
    thr = max(val_peaks)
    print("### 冻结阈值候选 = %.4f" % thr)

    print("### 验证 fault（故障后 10s 分数，应远高于阈值）")
    for s in SPLITS["validation"]:
        for case in ["gain080", "gain060"]:
            z, _ = load("validation", s)
            fx = build_XY(z, case, mu_f, sd_f, mu_c, sd_c)
            err = ((fx @ W) * ys - y_value(z, case)) / error_sd
            inst = np.mean(err ** 2, axis=1)
            sc = rolling_rms(inst)
            print("  val %d %s: post10s p50=%.3f max=%.3f" % (s, case,
                  np.nanpercentile(sc[600:], 50), np.nanmax(sc[600:])))

    print("### 诊断：test normal 3506-3511 条件化分数（不参与拟合，最终复核用新 seed）")
    for s in SPLITS["test"]:
        z, _ = load("test", s)
        fx = build_XY(z, "normal", mu_f, sd_f, mu_c, sd_c)
        err = ((fx @ W) * ys - y_value(z, "normal")) / error_sd
        inst = np.mean(err ** 2, axis=1)
        sc = rolling_rms(inst)
        print("  test %d normal: p50=%.3f p99=%.3f max=%.3f %s" % (
            s, np.nanpercentile(sc, 50), np.nanpercentile(sc, 99), np.nanmax(sc),
            "  <阈值OK" if np.nanmax(sc) < thr else "  >阈值!"))
    print("### DONE")


if __name__ == "__main__":
    main()
