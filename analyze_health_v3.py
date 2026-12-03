# -*- coding: utf-8 -*-
"""analyze_health_v3.py -- V3 预注册评价（自校准创新主检测 + V2 冻结对照）

在采集前写好本脚本（预注册）：
  - 主检测器：自校准创新。参考模型 = V2 healthy_reference.npz（冻结 W）。
    score_t = RMS_t / median(RMS[60:240])，合格帧 ≥240，3 连续窗报警。
    阈值 = V2 验证 normal 合并 p99 × 1.10（重算应恒等于 1.3215，冻结值在 protocol）。
  - 冻结对照：原 rho（VARX 谱，V2 同款 SS/US/持久规则）与原创新（V2 同款评分）。
  - 验收门槛：检出≥80%、episode 误报≤10%、覆盖≥80%。
"""
import os
import json
from collections import deque
import numpy as np

BASE = os.path.dirname(os.path.abspath(__file__))
V2 = os.path.join(BASE, "results", "health_labeled_v2")
V3 = os.path.join(BASE, "results", "health_labeled_v3")
SPLITS = json.load(open(os.path.join(V3, "protocol.json"), encoding="utf-8"))["splits"]
CASES = ["normal", "gain080", "gain060"]
SS = np.array([.01] * 3 + [.1] * 3 + [.05] * 3 + [.2] * 3)
US = np.array([.05] * 5 + [.01] * 3 + [.1] * 3 + [.04] * 3 + [.006] * 3)
B0, B1, ELIG = 60, 240, 240


class Spectrum:  # 与 V2 analyze 相同的 rho 计算
    def __init__(self):
        self.rows = deque()
        self.xx = np.zeros((30, 30))
        self.xy = np.zeros((30, 12))

    def update(self, pre, u, post):
        x = np.r_[pre / SS, u / US, 1.]
        y = post / SS
        if len(self.rows) == 60:
            a, b = self.rows.popleft()
            self.xx -= np.outer(a, a)
            self.xy -= np.outer(a, b)
        self.rows.append((x, y))
        self.xx += np.outer(x, x)
        self.xy += np.outer(x, y)
        value, eligible = np.nan, False
        if len(self.rows) == 60:
            penalty = np.eye(30) * 1e-4
            penalty[-1, -1] = 1e-8
            W = np.linalg.solve(self.xx + penalty, self.xy)
            value = float(abs(np.linalg.eigvals(W[:12])).max())
            X = np.array([r[0] for r in self.rows])
            active = X[:, :-1].std(0) > 1e-5
            design = np.c_[X[:, :-1][:, active], np.ones(60)]
            rank = int(np.linalg.matrix_rank(design, tol=1e-5))
            needed = int(active.sum() + 1)
            eligible = rank == needed and active[:12].sum() >= 6
        return value, eligible


def load_v2(split, seed):
    return np.load(os.path.join(V2, split, "seed_%d" % seed, "corpus.npz"))


def load_v3(seed):
    return np.load(os.path.join(V3, "test", "seed_%d" % seed, "corpus.npz"))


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


def sustained(mask, n=3):
    a = np.zeros(len(mask), bool)
    count = 0
    for i, v in enumerate(mask):
        count = count + 1 if v else 0
        a[i] = count >= n
    return a


def wilson(k, n):
    if n == 0:
        return None
    z = 1.959963984540054
    mid = (k / n + z * z / (2 * n)) / (1 + z * z / n)
    half = z * np.sqrt(k / n * (1 - k / n) / n + z * z / (4 * n * n)) / (1 + z * z / n)
    return [float(max(0, mid - half)), float(min(1, mid + half))]


def main():
    ref = np.load(os.path.join(V2, "healthy_reference.npz"))
    ref = (ref["W"], ref["mu"], ref["sd"], ref["ys"], ref["error_sd"])

    # 1) 重算阈值（验证 normal 合并 p99 × 1.10），必须与预注册值一致
    allv = []
    for s in SPLITS["validation"]:
        z = load_v2("validation", s)
        allv.append(selfcal(innovation_raw(z, "normal", ref)))
    allv = np.concatenate(allv)
    allv = allv[np.isfinite(allv)]
    thr = float(np.percentile(allv, 99) * 1.10)
    frozen = json.load(open(os.path.join(V3, "protocol.json"), encoding="utf-8"))["primary_detector"]["threshold_frozen_value"]
    print("### 阈值重算 = %.6f（预注册 = %.6f）%s" % (thr, frozen, "一致 ✓" if abs(thr - frozen) < 1e-9 else "不一致 ✗ 中止"))
    if abs(thr - frozen) >= 1e-9:
        raise SystemExit(1)

    # 2) 评分 V3 test（三种评分流：自校准创新 / 原创新 / 原 rho）
    scores = {}
    for seed in SPLITS["test"]:
        z = load_v3(seed)
        for case in CASES:
            pre = z[case + "_pre"]
            u = z[case + "_input"]
            post = z[case + "_post"]
            n = len(pre)
            rms = innovation_raw(z, case, ref)
            sc_self = selfcal(rms)
            rho = np.full(n, np.nan)
            rho_el = np.zeros(n, bool)
            sp = Spectrum()
            for i in range(n):
                rho[i], rho_el[i] = sp.update(pre[i], u[i], post[i])
            scores[(seed, case)] = dict(selfcal=sc_self, rho=rho, rho_el=rho_el,
                                        orig_inn=rms, orig_el=np.isfinite(rms))

    # 3) 预注册主检测器评价
    rows = []
    for seed in SPLITS["test"]:
        z = load_v3(seed)
        sch = json.load(open(os.path.join(V3, "test", "seed_%d" % seed, "schema.json"), encoding="utf-8"))
        scheduled = sch["onset_s"]
        onset = float(np.ceil(scheduled * 60 - 1e-10) / 60)
        for case in CASES:
            sc = scores[(seed, case)]["selfcal"]
            eligible = np.isfinite(sc)
            alarm = sustained(eligible & (sc > thr), 3)
            pre_t = np.arange(len(sc)) / 60
            t = (np.arange(len(sc)) + 1) / 60
            edges = alarm & ~np.r_[False, alarm[:-1]]
            after = np.flatnonzero(edges & (pre_t >= onset))
            rows.append(dict(seed=seed, case=case, fault=case != "normal",
                             alarm_any=bool(alarm.any()), alarm_time_s=float(t[after[0]]) if len(after) else None,
                             delay_s=float(t[after[0]]) - onset if len(after) else None,
                             prefault=bool(alarm[pre_t < onset].any()) if case != "normal" else None,
                             window_fpr=float(alarm[ELIG:].mean()) if case == "normal" else None))

    healthy = [r for r in rows if not r["fault"]]
    fault = [r for r in rows if r["fault"]]
    fp = sum(r["alarm_any"] for r in healthy)
    det = sum(r["alarm_time_s"] is not None for r in fault)
    delays = [r["delay_s"] for r in fault if r["delay_s"] is not None]
    cover = (1440 - ELIG) / 1440
    result = dict(
        detector="self-calibrated innovation",
        threshold=thr,
        episode_FPR=fp / len(healthy), false_alarm_episodes=fp, healthy_episodes=len(healthy),
        FPR_Wilson95=wilson(fp, len(healthy)),
        fault_detection_rate=det / len(fault), detected_episodes=det, fault_episodes=len(fault),
        detection_Wilson95=wilson(det, len(fault)),
        median_delay_s=float(np.median(delays)) if delays else None,
        by_severity={c: dict(n=sum(r["case"] == c for r in fault),
                             detected=sum(r["alarm_time_s"] is not None for r in fault if r["case"] == c))
                     for c in ["gain080", "gain060"]},
        eligible_fraction=cover,
        gate_pass=bool(fp / len(healthy) <= .1 and det / len(fault) >= .8 and cover >= .8),
        episodes=rows)
    print(json.dumps({k: v for k, v in result.items() if k != "episodes"}, indent=2, ensure_ascii=False))

    # 4) 冻结对照（原 rho / 原创新，V2 规则）
    controls = {}
    for name, thr0, key in [("rho_original", 1.0324683362234277, "rho"),
                            ("innovation_original", 1.5045100743962, "orig_inn")]:
        cr = []
        for seed in SPLITS["test"]:
            z = load_v3(seed)
            sch = json.load(open(os.path.join(V3, "test", "seed_%d" % seed, "schema.json"), encoding="utf-8"))
            onset = float(np.ceil(sch["onset_s"] * 60 - 1e-10) / 60)
            for case in CASES:
                sc = scores[(seed, case)][key]
                if name == "rho_original":
                    el = scores[(seed, case)]["rho_el"]
                else:
                    el = np.isfinite(sc)
                alarm = sustained(el & (sc > thr0), 3)
                pre_t = np.arange(len(sc)) / 60
                t = (np.arange(len(sc)) + 1) / 60
                edges = alarm & ~np.r_[False, alarm[:-1]]
                after = np.flatnonzero(edges & (pre_t >= onset))
                cr.append(dict(seed=seed, case=case, fault=case != "normal",
                               alarm_any=bool(alarm.any()),
                               new_after_fault=bool(len(after)) if case != "normal" else None,
                               delay_s=float(t[after[0]]) - onset if len(after) else None,
                               window_fpr=float(alarm[59:].mean()) if case == "normal" else None))
        h = [r for r in cr if not r["fault"]]
        f = [r for r in cr if r["fault"]]
        controls[name] = dict(threshold=thr0,
                              episode_FPR=sum(r["alarm_any"] for r in h) / len(h),
                              fault_detection_rate=sum(r["new_after_fault"] for r in f) / len(f),
                              median_delay_s=float(np.median([r["delay_s"] for r in f if r["delay_s"] is not None])) if any(r["delay_s"] is not None for r in f) else None,
                              gate_pass=False)
    print(json.dumps({"frozen_controls": controls}, indent=2, ensure_ascii=False))

    out = os.path.join(V3, "evaluation_v3.json")
    if os.path.exists(out):
        raise RuntimeError("evaluation_v3.json 已存在，拒绝覆盖")
    with open(out, "w", encoding="utf-8") as f:
        json.dump(dict(primary=result, controls=controls,
                       threshold_recompute_check=abs(thr - frozen) < 1e-9), f, indent=2, ensure_ascii=False)
    print("### 已存 evaluation_v3.json")
    print("### DONE")


if __name__ == "__main__":
    main()
