# -*- coding: utf-8 -*-
"""w4_calibration_1p6.py -- 1.6 校准复核（protocol: results/w4_calibration_1p6/protocol.md）

冻结 GP 超参（不重训）重放 1.6 的预测，与常数带基线比较：
interval score（含宽度/miss 惩罚）、PIT 校准曲线、coverage/width。
"""
import json
import sys
from pathlib import Path

import numpy as np
from scipy.stats import kstest, norm

ROOT = Path(__file__).resolve().parent
BASE = str(ROOT)
E2 = ROOT / "results" / "causal_yaw90_e2"
HO = ROOT / "results" / "w7_heldout"
OUT = ROOT / "results" / "w4_calibration_1p6"
sys.path.insert(0, BASE)

from fir_residual_gp_1p6 import (  # noqa: E402  只读复用同一 1.6 管线
    POS_ATT, fir_predict_all, gp_predict, load_models)

Z = 1.959963985
ALPHA = 0.05


def interval_metrics(y, mu, sd):
    lo, hi = mu - Z * sd, mu + Z * sd
    inside = (y >= lo) & (y <= hi)
    width = float(np.mean(hi - lo))
    below = np.maximum(lo - y, 0.0)
    above = np.maximum(y - hi, 0.0)
    is_ = float(np.mean((hi - lo) + (2.0 / ALPHA) * (below + above)))
    return dict(coverage=float(inside.mean()), width=width, interval_score=is_, n=int(len(y)))


def constant_metrics(y, q):
    lo, hi = np.full_like(y, -q), np.full_like(y, q)
    inside = (y >= lo) & (y <= hi)
    below = np.maximum(lo - y, 0.0)
    above = np.maximum(y - hi, 0.0)
    return dict(coverage=float(inside.mean()), width=float(2 * q),
                interval_score=float(np.mean((hi - lo) + (2.0 / ALPHA) * (below + above))),
                q95_train=float(q), n=int(len(y)))


def main():
    assert (OUT / "protocol.md").exists(), "protocol 必须先落盘"
    if (OUT / "result.json").exists():
        raise RuntimeError("Refusing overwrite")
    frozen = json.loads((ROOT / "results" / "fir_residual_gp_1p6" / "result.json")
                        .read_text(encoding="utf-8"))
    models = load_models()

    # ---- 训练残差（与 1.6 完全一致）与子集回放 ----
    tr_r, tr_f = [], []
    for s in (1106, 1107):
        z = np.load(E2 / ("seed_%d" % s) / "long_steps.npz")
        meta = z["metadata"]
        r, f = fir_predict_all(E2 / ("seed_%d" % s), models)
        sel = np.isin(meta[:, 0], list(range(40)))
        tr_r.append(r[sel])
        tr_f.append(f[sel])
    R = np.concatenate(tr_r).reshape(-1, 6)          # [57600,6]
    F = np.concatenate(tr_f).reshape(-1, 8)          # [57600,8]
    rng = np.random.default_rng(0)
    idxs = [rng.choice(len(R), 1500, replace=False) for _ in range(6)]

    # ---- 留出集 ----
    rows = {}
    for name, folder in [("w7_3906", HO / "seed_3906"), ("w7_3907", HO / "seed_3907"),
                         ("w7_3908", HO / "seed_3908"), ("w7_3909", HO / "seed_3909"),
                         ("w7_3910", HO / "seed_3910"), ("w7_3911", HO / "seed_3911"),
                         ("e1_1108", E2 / "seed_1108")]:
        r, f = fir_predict_all(folder, models)
        rows[name] = (r, f)
    for s in (1106, 1107):
        z = np.load(E2 / ("seed_%d" % s) / "long_steps.npz")
        meta = z["metadata"]
        r, f = fir_predict_all(E2 / ("seed_%d" % s), models)
        sel = ~np.isin(meta[:, 0], list(range(40)))
        rows["e1_%d_ood" % s] = (r[sel], f[sel])

    # ---- 逐通道：冻结 GP 预测 + 常数带基线 ----
    per_channel = {}
    pool = {"w7": {"y": [], "mu": [], "sd": [], "pit": []}}
    for c in range(6):
        params_log = np.log(np.array(frozen["gp"][str(c)]["params"], dtype=float))
        rtr = R[:, c]
        ftr = F
        idx = idxs[c]
        q95 = float(np.quantile(np.abs(rtr), 0.95))
        ch = {"gp": {}, "const": {}, "q95_train": q95}
        for name, (r, f) in rows.items():
            y = r[:, :, c].reshape(-1)
            mu, var = gp_predict(params_log, ftr[idx], rtr[idx], f.reshape(-1, 8))
            sd = np.sqrt(np.maximum(var, 1e-12))
            ch["gp"][name] = interval_metrics(y, mu, sd)
            ch["const"][name] = constant_metrics(y, q95)
            if name.startswith("w7_"):
                pool["w7"]["y"].append(y)
                pool["w7"]["mu"].append(mu)
                pool["w7"]["sd"].append(sd)
                ch["gp"][name]["pit_mean"] = float(np.mean(norm.cdf((y - mu) / sd)))
        per_channel[str(c)] = ch
        print("channel %d done" % c, flush=True)

    # ---- 汇总（w7 主集，按通道归一后聚合，避免混单位）----
    y = np.concatenate(pool["w7"]["y"])
    mu = np.concatenate(pool["w7"]["mu"])
    sd = np.concatenate(pool["w7"]["sd"])
    gp_all = interval_metrics(y, mu, sd)
    const_all = {k: np.mean([per_channel[str(c)]["const"]["w7_3906"][k] for c in range(6)])
                 for k in ("coverage", "width", "interval_score")}
    ratios = [per_channel[str(c)]["gp"]["w7_3906"]["interval_score"]
              / per_channel[str(c)]["const"]["w7_3906"]["interval_score"] for c in range(6)]
    covs = [per_channel[str(c)]["gp"]["w7_3906"]["coverage"] for c in range(6)]
    widths = [per_channel[str(c)]["gp"]["w7_3906"]["width"]
              / per_channel[str(c)]["const"]["w7_3906"]["width"] for c in range(6)]
    pit = norm.cdf((y - mu) / sd)
    hist, edges = np.histogram(pit, bins=10, range=(0.0, 1.0))
    hist = hist / len(pit)
    ks = float(kstest(pit, "uniform").statistic)
    reproduction = float(gp_all["coverage"])
    checks = dict(
        is_ratio_le_0p95=bool(float(np.mean(ratios)) <= 0.95),
        coverage_within_0p02=bool(abs(float(np.mean(covs)) - 0.95) <= 0.02),
        pit_ks_le_0p05=bool(ks <= 0.05),
        width_ratio_le_1=bool(float(np.mean(widths)) <= 1.0),
    )
    verdict = "calibration_has_value" if all(checks.values()) else "degenerate_confirmed"
    result = dict(
        task="1.6 calibration re-check: interval score / PIT / constant-band baseline",
        protocol="results/w4_calibration_1p6/protocol.md",
        frozen_gp_from="results/fir_residual_gp_1p6/result.json",
        per_channel=per_channel,
        w7_pooled=dict(gp=gp_all,
                       const_means=const_all,
                       is_ratio_mean_of_channels=float(np.mean(ratios)),
                       is_ratio_per_channel=[float(x) for x in ratios],
                       coverage_per_channel=[float(x) for x in covs],
                       width_ratio_per_channel=[float(x) for x in widths]),
        pit=dict(hist10=[float(x) for x in hist], edges=[float(x) for x in edges],
                 ks_uniform=ks, n=int(len(pit))),
        reproduction=dict(coverage_vs_old_0p9919305555555555=reproduction,
                         matches_old=bool(abs(reproduction - 0.9919305555555555) < 1e-3)),
        decision=dict(checks=checks, verdict=verdict),
        note="冻结 GP 超参、不重训；主集 w7 3906-3911；常数带 q95 由训练残差定；"
             "interval score 用 α=0.05（95% 中心区间）。")
    (OUT / "result.json").write_text(json.dumps(result, ensure_ascii=False, indent=2),
                                     encoding="utf-8")
    print(json.dumps(dict(verdict=verdict, checks=checks,
                          is_ratio=float(np.mean(ratios)), ks=ks,
                          coverage=float(np.mean(covs)),
                          reproduction=reproduction), ensure_ascii=False, indent=1))
    print("DONE")


if __name__ == "__main__":
    main()
