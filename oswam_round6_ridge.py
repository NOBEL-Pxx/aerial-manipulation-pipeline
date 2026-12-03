# -*- coding: utf-8 -*-
"""oswam_round6_ridge.py -- round6 岭回归线性上界（PREREG_round6 §ridge）

口径（写死）：
  · 特征：与网络同一 173 维 —— cond(76 = 28 obs + 48 cmd) + z(96) + t(1)；
  · 目标：v = (a − σ·ε)/σ（与训练损失同式），每窗采样 R=8 组 (σ, ε)，RandomState(0) 确定性；
  · 训练行数 = 960 窗 × 8 = 7,680；
  · λ 九点对数网格 1e-4 … 1e4；**5 折按窗口分折**（同一窗的所有行只进同一折，防泄漏）；
  · 选择准则：折外 MSE 最小；选定后在全训练行上重拟合；
  · 留出只评一次：A2 协议（z = 0.5ε、σ = 0.5、一步 Euler），6 个留出 seed、eps seed=0；
  · 参数量 = 173×96 + 96 = 16,704（与预注册一致）。

用法：python -X utf8 oswam_round6_ridge.py
"""
import hashlib
import json
import sys
import time
from pathlib import Path

import numpy as np

BASE = Path(__file__).resolve().parent
sys.path.insert(0, str(BASE))
sys.path.insert(0, r"C:\Users\Administrator\Downloads\CausalPhi_CVPR\core")

import oswam_round1_train as T                                   # noqa: E402

R6 = BASE / "results" / "oswam_round6"
HO = Path(T.HO)
LAMBDAS = tuple(10.0 ** k for k in range(-4, 5))   # 1e-4 … 1e4（9 点）
N_FOLDS = 5
R_PER_WINDOW = 8


def _sha(p: Path) -> str:
    h = hashlib.sha256(); h.update(p.read_bytes()); return h.hexdigest()


def build_rows(configs=list(range(40))):
    """返回 X(7680,173)、Y(7680,96)、窗索引、标准化量。"""
    tr_obs, tr_cmd, tr_a = [], [], []
    for s in T.TRAIN_SEEDS:
        z = T.load_npz(Path(T.E2) / ("seed_%d" % s) / "long_steps.npz")
        sel = np.isin(z["metadata"][:, 0], configs)
        o, c, a = T.slices(z)
        tr_obs.append(o[sel]); tr_cmd.append(c[sel]); tr_a.append(a[sel])
    X0 = np.concatenate(tr_obs); Cmd = np.concatenate(tr_cmd); A = np.concatenate(tr_a)
    W = len(X0)
    xmu, xsd = X0.mean(0), X0.std(0).clip(1e-2)
    cmu, csd = Cmd.reshape(-1, 6).mean(0), Cmd.reshape(-1, 6).std(0).clip(1e-6)
    ymu, ysd = A.reshape(-1, 12).mean(0), A.reshape(-1, 12).std(0).clip(1e-6)
    cond = np.concatenate([(X0 - xmu) / xsd, ((Cmd - cmu) / csd).reshape(W, -1)], axis=1)
    atrg = ((A - ymu) / ysd).reshape(W, T.N_OUT)
    rng = np.random.RandomState(0)
    sig = rng.uniform(T.SIGMA_LO, T.SIGMA_HI, size=(W, R_PER_WINDOW)).astype(np.float64)
    eps = rng.randn(W, R_PER_WINDOW, T.N_OUT).astype(np.float64)
    Xs, Ys, wid = [], [], []
    for r in range(R_PER_WINDOW):
        sr = sig[:, r][:, None]
        er = eps[:, r]
        zr = sr * er
        Xs.append(np.concatenate([cond, zr, sr], axis=1))          # 76 + 96 + 1 = 173
        Ys.append((atrg - zr) / sr)                                 # (a - z)/σ
        wid.append(np.arange(W))
    return (np.concatenate(Xs).astype(np.float64), np.concatenate(Ys), np.concatenate(wid),
            dict(xmu=xmu, xsd=xsd, cmu=cmu, csd=csd, ymu=ymu, ysd=ysd), W)


def ridge_fit(X, Y, lam):
    n = X.shape[1]
    A = X.T @ X + lam * np.eye(n)
    return np.linalg.solve(A, X.T @ Y)


def mean_cv_mse(X, Y, wid, folds):
    best = None
    for lam in LAMBDAS:
        errs, n = 0.0, 0
        for k in range(N_FOLDS):
            tr = folds != k
            va = ~tr
            Wm = ridge_fit(X[tr], Y[tr], lam)
            errs += float(np.sum((X[va] @ Wm - Y[va]) ** 2)); n += int(va.sum())
        mse = errs / n
        if best is None or mse < best[1]:
            best = (lam, mse)
        print("  λ=%.0e  cv_mse=%.6e" % (lam, mse))
    return best


def evaluate(Wm, norm):
    xmu, xsd, cmu, csd, ymu, ysd = (norm[k] for k in ("xmu", "xsd", "cmu", "csd", "ymu", "ysd"))
    rs = []
    for sd in T.HELDOUT_SEEDS:
        z = T.load_npz(HO / ("seed_%d" % sd) / "long_steps.npz")
        obs, cmd, a_true = T.slices(z)
        cond = np.concatenate([(obs - xmu) / xsd, ((cmd - cmu) / csd).reshape(len(obs), -1)],
                              axis=1)
        eps = np.random.RandomState(0).randn(len(obs), T.N_OUT)
        zz = (T.SIG_R * eps)
        tt = np.full((len(obs), 1), T.SIG_R)
        v = np.concatenate([cond, zz, tt], axis=1) @ Wm
        a_hat = (zz + T.SIG_R * v).reshape(-1, T.N, 12) * ysd + ymu
        rs.append(T.delta_r2(a_hat, a_true))
    return {"A2_ridge_mean": float(np.mean(rs)), "r2_per_seed": [float(x) for x in rs]}


def main() -> int:
    t0 = time.perf_counter()
    X, Y, wid, norm, W = build_rows()
    print("[ROWS] windows=%d rows=%d feat=%d target=%d params=%d"
          % (W, X.shape[0], X.shape[1], Y.shape[1], X.shape[1] * Y.shape[1] + Y.shape[1]))
    folds = (wid % N_FOLDS).astype(int)     # 按窗口分折：同窗所有行同折
    lam, cv = mean_cv_mse(X, Y, wid, folds)
    Wm = ridge_fit(X, Y, lam)
    ev = evaluate(Wm, norm)
    ref = json.loads((BASE / "results/oswam_round1/result_round2.json").read_text(encoding="utf-8"))
    a2_net = ref["arms"]["A2"]["r2_mean"]
    doc = {"what": "round6 岭回归线性上界（同 173 维特征）",
           "features": "cond(76)+z(96)+t(1)=173", "target": "(a - σ·ε)/σ",
           "rows": int(X.shape[0]), "windows": int(W), "r_per_window": R_PER_WINDOW,
           "lambdas": list(LAMBDAS), "selected_lambda": lam, "cv_mse": cv,
           "cv_scheme": "5 折按窗口分折（同窗所有行同折，防泄漏）",
           "params": int(X.shape[1] * Y.shape[1] + Y.shape[1]),
           "evaluation": ev, "network_A2_ref": a2_net,
           "linear_above_network": bool(ev["A2_ridge_mean"] > a2_net),
           "interpretation_rule": ("若 ridge > 网络 A2 -> 必须写「同特征线性上界高于网络」，"
                                   "不得归因容量不足（预注册 §ridge）"),
           "wall_s": time.perf_counter() - t0}
    p = R6 / "ridge.json"
    p.write_text(json.dumps(doc, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print("[RIDGE] λ*=%.0e cv_mse=%.3e  A2_ridge=%.6f  (网络 A2=%.6f, 线性更高=%s)  wall=%.1fs"
          % (lam, cv, ev["A2_ridge_mean"], a2_net, doc["linear_above_network"], doc["wall_s"]))
    print("[OUT] ridge.json %d B %s" % (p.stat().st_size, _sha(p)[:16]))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
