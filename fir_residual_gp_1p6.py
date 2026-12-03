# -*- coding: utf-8 -*-
"""fir_residual_gp_1p6.py -- 1.6 I1 FIR 残差 GP 校准

协议：results/fir_residual_gp_1p6/protocol.md（冻结）。
冻结 FIR 资产（fir_models.npz）预测 pos+att 六通道响应；残差 r = truth − fir_pred。
每通道独立 GP（RBF + 白噪声，对数边际似然优化，重启 2 次），训练 = 1106+1107
configs 0-39 残差均匀子采样 1500 点，特征 = [t/60, ctx(7)]。
留出覆盖判据：|r − μ̂| ≤ 2σ̂ 的比例；主判据 = W7 留出 3906–3911 合并 ≥95%。
"""
import json
import os
import sys
import time
from pathlib import Path

import numpy as np
from scipy.linalg import cholesky, solve_triangular
from scipy.optimize import minimize

BASE = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划"
E2 = Path(BASE) / "results" / "causal_yaw90_e2"
HO = Path(BASE) / "results" / "w7_heldout"
sys.path.insert(0, BASE)

from world_model_pipeline import fir_response  # noqa: E402  只读 v1 实现

POS_ATT = [6, 7, 8, 12, 13, 14]


def load_models():
    fz = np.load(Path(BASE) / "results" / "wm_pipeline" / "fir_models.npz")
    return {j: fz["m%d" % j] for j in range(6)}


def fir_predict_all(folder, models):
    z = np.load(folder / "long_steps.npz")
    schema = json.load(open(folder / "schema.json", encoding="utf-8"))
    post = z["post"]
    fact = z["factual"]
    applied = z["applied_target"]
    fapp = z["factual_applied_target"]
    meta = z["metadata"]
    n = len(post)
    resid = np.zeros((n, 60, len(POS_ATT)))
    feats = np.zeros((n, 60, 8))
    for i in range(n):
        cfg = int(meta[i, 0])
        joint = int(meta[i, 1])
        ctx = np.array([1.0, *schema["conditions"][cfg]["target"][:5],
                        schema["conditions"][cfg]["height"]])
        kernel = (ctx @ models[joint]).reshape(60, 28)
        dose = applied[i, :, joint] - fapp[i, :, joint]
        pred = fir_response(kernel, dose)
        truth = post[i] - fact[i]
        resid[i] = truth[:, POS_ATT] - pred[:, POS_ATT]
        feats[i, :, 0] = np.arange(60) / 60.0
        feats[i, :, 1:] = ctx
    return resid, feats


def gp_fit(X, y, restarts=2):
    """RBF(单尺度)+白噪声 GP；对数边际似然 L-BFGS-B，重启取优。返回 (log l, log s2, log n2)。"""

    def build(p):
        l = np.exp(p[0])
        s2 = np.exp(p[1])
        n2 = np.exp(p[2])
        d = ((X[:, None, :] - X[None, :, :]) ** 2).sum(-1)
        return s2 * np.exp(-d / (2 * l * l)) + (n2 + 1e-8) * np.eye(len(X))

    def nll(p):
        try:
            k = build(p)
            if not np.isfinite(k).all():
                return 1e12
            l = cholesky(k, lower=True)
            alpha = solve_triangular(l.T, solve_triangular(l, y, lower=True))
            return float(0.5 * y @ alpha + np.log(np.diag(l)).sum() + 0.5 * len(y) * np.log(2 * np.pi))
        except (np.linalg.LinAlgError, ValueError):
            return 1e12

    bounds = [(np.log(1e-3), np.log(1e2)), (np.log(1e-6), np.log(1e4)), (np.log(1e-8), np.log(1e2))]
    best = None
    for r in range(restarts):
        p0 = np.log([1.0, 1.0, 0.1]) + 0.3 * np.random.default_rng(r).normal(size=3)
        p0 = np.clip(p0, [b[0] for b in bounds], [b[1] for b in bounds])
        res = minimize(nll, p0, method="L-BFGS-B", bounds=bounds)
        if best is None or res.fun < best[0]:
            best = (res.fun, res.x)
    return best[1]


def gp_predict(params, Xtr, ytr, Xte, chunk=20000):
    l = np.exp(params[0])
    s2 = np.exp(params[1])
    n2 = np.exp(params[2])
    k = s2 * np.exp(-((Xtr[:, None, :] - Xtr[None, :, :]) ** 2).sum(-1) / (2 * l * l)) \
        + (n2 + 1e-8) * np.eye(len(Xtr))
    lc = cholesky(k, lower=True)
    alpha = solve_triangular(lc.T, solve_triangular(lc, ytr, lower=True))
    mus, vars_ = [], []
    for i in range(0, len(Xte), chunk):
        xb = Xte[i:i + chunk]
        ks = s2 * np.exp(-((xb[:, None, :] - Xtr[None, :, :]) ** 2).sum(-1) / (2 * l * l))
        mus.append(ks @ alpha)
        v = solve_triangular(lc, ks.T, lower=True)
        vars_.append(s2 + n2 - (v ** 2).sum(0))
    return np.concatenate(mus), np.concatenate(vars_)


def coverage(r, mu, var):
    inside = np.abs(r - mu) <= 2.0 * np.sqrt(np.maximum(var, 1e-12))
    return float(inside.mean()), len(r)


def main():
    out = Path(BASE) / "results" / "fir_residual_gp_1p6"
    models = load_models()
    # ---- 训练集：1106+1107 configs 0-39 残差 ----
    tr_resid, tr_feats = [], []
    for s in (1106, 1107):
        z = np.load(E2 / ("seed_%d" % s) / "long_steps.npz")
        meta = z["metadata"]
        r, f = fir_predict_all(E2 / ("seed_%d" % s), models)
        sel = np.isin(meta[:, 0], list(range(40)))
        tr_resid.append(r[sel])
        tr_feats.append(f[sel])
    R = np.concatenate(tr_resid)   # [960,60,6]
    F = np.concatenate(tr_feats)   # [960,60,8]
    rng = np.random.default_rng(0)
    # ---- 留出集 ----
    rows = {}
    for name, folder in [("w7_3906", HO / "seed_3906"), ("w7_3907", HO / "seed_3907"),
                         ("w7_3908", HO / "seed_3908"), ("w7_3909", HO / "seed_3909"),
                         ("w7_3910", HO / "seed_3910"), ("w7_3911", HO / "seed_3911"),
                         ("e1_1108", E2 / "seed_1108")]:
        r, f = fir_predict_all(folder, models)
        rows[name] = (r, f)
    # OOD configs 40-49 of 1106/1107
    for s in (1106, 1107):
        z = np.load(E2 / ("seed_%d" % s) / "long_steps.npz")
        meta = z["metadata"]
        r, f = fir_predict_all(E2 / ("seed_%d" % s), models)
        sel = ~np.isin(meta[:, 0], list(range(40)))
        rows["e1_%d_ood" % s] = (r[sel], f[sel])

    result = dict(gp={}, coverage={})
    w7_main = {"r": [], "mu": [], "var": []}
    for c in range(len(POS_ATT)):
        t0 = time.perf_counter()
        rtr = R[:, :, c].reshape(-1)
        ftr = F.reshape(-1, 8)
        idx = rng.choice(len(rtr), 1500, replace=False)
        params = gp_fit(ftr[idx], rtr[idx])
        result["gp"][c] = dict(params=np.exp(params).tolist(), fit_wall_s=None)
        for name, (r, f) in rows.items():
            rte = r[:, :, c].reshape(-1)
            fte = f.reshape(-1, 8)
            mu, var = gp_predict(params, ftr[idx], rtr[idx], fte)
            cov, n = coverage(rte, mu, var)
            result["coverage"].setdefault(name, {})[c] = dict(coverage=cov, n=n)
            if name.startswith("w7_"):
                w7_main["r"].append(rte)
                w7_main["mu"].append(mu)
                w7_main["var"].append(var)
        print("channel %d done in %.1fs" % (c, time.perf_counter() - t0), flush=True)
    r_all = np.concatenate(w7_main["r"])
    mu_all = np.concatenate(w7_main["mu"])
    var_all = np.concatenate(w7_main["var"])
    cov_main, n_main = coverage(r_all, mu_all, var_all)
    per_channel = {str(c): float(coverage(
        np.concatenate(w7_main["r"][c * 6:(c + 1) * 6]),
        np.concatenate(w7_main["mu"][c * 6:(c + 1) * 6]),
        np.concatenate(w7_main["var"][c * 6:(c + 1) * 6]))[0])
                   for c in range(len(POS_ATT))}
    gate = bool(cov_main >= 0.95)
    result.update(main_criterion=dict(w7_heldout_pooled_coverage=cov_main, n=n_main,
                                      per_channel=per_channel, pass_ge_0p95=gate))
    result["honest"] = dict(
        fir_floor="FIR 本身 ΔR²≈0.9992（残差为毫米级细部），GP 是其上的薄残差项",
        contact_note="接触场景不确定性量化待抓取线语料（本阶段无接触语料，协议已注明）",
        no_tuning="核/特征/超参优化策略全部预注册冻结；若覆盖率不达 95% 按负结果记录")
    (out / "result.json").write_text(json.dumps(result, indent=2, ensure_ascii=False), encoding="utf-8")
    print(json.dumps(dict(w7_heldout_pooled_coverage=cov_main, per_channel=per_channel,
                          gate=gate), ensure_ascii=False, indent=2))
    print("DONE")


if __name__ == "__main__":
    main()
