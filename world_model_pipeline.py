# -*- coding: utf-8 -*-
"""world_model_pipeline.py -- 整合管线 v1（离线）

三组件同一 episode 影子运行：
  ① 结构先验预测：图掩码 FIR（8/8 图可达集掩码 × 上下文条件 FIR 核）——E1+头对头成果
  ② 结构监控：滑动 60 窗 VARX 谱半径 ρ_t（E3 探测器的在线版）——W6/E3 成果
  ③ 学习兜底：因果先验（W3 条件化 (V,U)+B）→ W7 一步流匹配修正器——W3/W7 成果

冻结资产：训练 1106+1107（configs 0-39）；本脚本在留出 seed 3906 上影子运行。
"""
import os
import sys
import json
import time
import numpy as np
import torch

BASE = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划"
E2 = os.path.join(BASE, "results", "causal_yaw90_e2")
HO = os.path.join(BASE, "results", "w7_heldout")
CORE = r"C:\Users\Administrator\Downloads\CausalPhi_CVPR\core"
sys.path.insert(0, BASE)
sys.path.insert(0, CORE)

from module2_control import estimate_corpus_base_matrices_control  # noqa: E402
from w7_actiongen import PriorNet, N, SIG, BODY, CH  # noqa: E402

SS = np.array([.01] * 3 + [.1] * 3 + [.05] * 3 + [.2] * 3)
M = 28
W = 60


def reachability_mask(G0, G1, thr=0.08):
    adj = (np.abs(G0.numpy()) > thr) | (np.abs(G1.numpy()) > thr)
    masks = []
    for j in range(6):
        seen = {j}
        frontier = [j]
        while frontier:
            src = frontier.pop()
            for dst in np.flatnonzero(adj[src]):
                if dst not in seen:
                    seen.add(int(dst))
                    frontier.append(int(dst))
        m = np.zeros(M, dtype=bool)
        m[list(seen)] = True
        masks.append(m)
    return masks


def fir_response(step_kernel, dose):
    increments = np.diff(np.r_[0., dose])
    return np.stack([np.convolve(increments, step_kernel[:, j])[:len(dose)]
                     for j in range(step_kernel.shape[1])], axis=1)


def build_assets():
    """训练 1106+1107 configs 0-39 冻结：图掩码、FIR 上下文模型、W7 修正器、因果先验。"""
    from scipy.linalg import toeplitz, solve_triangular
    # ---- 图掩码（池化辨识）----
    deltas = []
    for s in (1106, 1107):
        z = np.load(os.path.join(E2, "seed_%d" % s, "long_steps.npz"))
        d = z["post"] - z["factual"]
        deltas.append(d[np.isin(z["metadata"][:, 0], list(range(40)))])
    D = np.concatenate(deltas)
    dmu = D.mean(axis=(0, 1), keepdims=True)
    dsd = D.std(axis=(0, 1), keepdims=True).clip(1e-9)
    R0, R1, G0, G1 = estimate_corpus_base_matrices_control(
        torch.from_numpy(((D - dmu) / dsd).astype(np.float64)).unsqueeze(-1),
        channel_names=CH, lmbda_law=0.05, integrator_prior=True)
    masks = reachability_mask(G0, G1)

    # ---- 上下文条件 FIR（Codex 协议，config 0-39）----
    kernels = {j: [] for j in range(6)}
    contexts = []
    for s in (1106, 1107):
        z = np.load(os.path.join(E2, "seed_%d" % s, "long_steps.npz"))
        schema = json.load(open(os.path.join(E2, "seed_%d" % s, "schema.json"), encoding="utf-8"))
        applied = z["applied_target"]
        fact_app = z["factual_applied_target"]
        post = z["post"]
        meta = z["metadata"]
        for config in range(40):
            contexts.append([1., *schema["conditions"][config]["target"][:5],
                             schema["conditions"][config]["height"]])
            for joint in range(6):
                plus = np.flatnonzero((meta[:, 0] == config) & (meta[:, 1] == joint) & (meta[:, 2] == 1))[0]
                minus = np.flatnonzero((meta[:, 0] == config) & (meta[:, 1] == joint) & (meta[:, 2] == -1))[0]
                u = applied[plus, :, joint] - applied[minus, :, joint]
                du = np.diff(np.r_[0., u])
                matrix = np.tril(toeplitz(du))
                k = solve_triangular(matrix, post[plus] - post[minus], lower=True)
                k[:, ~masks[joint]] = 0.0                        # 图掩码
                kernels[joint].append(k)
    contexts = np.array(contexts)
    models = {j: np.linalg.lstsq(contexts, np.stack(kernels[j]).reshape(len(contexts), -1), rcond=None)[0]
              for j in range(6)}

    # ---- W7 修正器（噪声先验训练，冻结）+ 因果先验对象 ----
    from w7_heldout_eval import load_windows_dir  # 复用数据装载
    X0tr, Utr, Ytr = [], [], []
    for s in (1106, 1107):
        a, b, c, _ = load_windows_dir(E2, s)
        X0tr.append(a)
        Utr.append(b)
        Ytr.append(c)
    Xall = np.concatenate(X0tr)
    Uall = np.concatenate(Utr)
    Yall = np.concatenate(Ytr)
    xmu, xsd = Xall.mean(0), Xall.std(0).clip(1e-9)
    ymu, ysd = Yall.reshape(-1, 12).mean(0), Yall.reshape(-1, 12).std(0).clip(1e-9)
    cond_tr = np.concatenate([(Xall - xmu) / xsd, Uall.reshape(len(Uall), -1) / 1.0], axis=1).astype(np.float32)
    y_tr = ((Yall - ymu) / ysd).reshape(len(Yall), -1).astype(np.float32)
    T = torch.from_numpy(cond_tr)
    Yt = torch.from_numpy(y_tr)
    vnet = PriorNet(h=32)
    opt = torch.optim.Adam(vnet.parameters(), lr=1e-3)
    for epoch in range(400):
        vnet.train()
        perm = torch.randperm(len(T))
        for i in range(0, len(T), 256):
            b = perm[i:i + 256]
            eps = torch.randn(len(b), 96)
            a_init = SIG * eps
            v_tgt = (a_init - Yt[b]) / SIG
            loss = ((vnet(T[b], a_init) - v_tgt) ** 2).mean()
            opt.zero_grad()
            loss.backward()
            opt.step()
    vnet.eval()

    from w7_actiongen import CausalPrior
    cp = CausalPrior([1106, 1107], list(range(40)))
    sch = [json.load(open(os.path.join(E2, "seed_%d" % s, "schema.json"), encoding="utf-8")) for s in (1106, 1107)]
    assets = dict(masks=masks, models=models, vnet=vnet, cp=cp, sch=sch,
                  xmu=xmu, xsd=xsd, ymu=ymu, ysd=ysd, G0=G0.numpy(), G1=G1.numpy())
    os.makedirs(os.path.join(BASE, "results", "wm_pipeline"), exist_ok=True)
    torch.save(vnet.state_dict(), os.path.join(BASE, "results", "wm_pipeline", "vnet.pt"))
    np.savez(os.path.join(BASE, "results", "wm_pipeline", "fir_models.npz"),
             **{("m%d" % j): models[j] for j in range(6)},
             contexts=contexts, g0=G0.numpy(), g1=G1.numpy(), xmu=xmu, xsd=xsd, ymu=ymu, ysd=ysd)
    return assets


def sliding_rho(post_window):
    """60 窗滑动一步 VAR 谱半径（E3 在线版；逐窗标准化避免近恒等拟合恒为 1）。"""
    n = len(post_window)
    rho = np.full(n, np.nan)
    if n < W:
        return rho
    for t in range(W - 1, n):
        pre = post_window[t - W + 1:t + 1]          # [60,28]
        sdw = pre.std(axis=0).clip(1e-9)
        z = (pre - pre.mean(axis=0)) / sdw
        X = z[:-1]
        Y = z[1:]
        penalty = np.eye(28) * 1e-4
        Wm = np.linalg.solve(X.T @ X + penalty, X.T @ Y)
        rho[t] = float(np.abs(np.linalg.eigvals(Wm)).max())
    return rho


def main():
    np.random.seed(0)
    torch.manual_seed(0)
    assets = build_assets()
    masks, models, vnet, cp = assets["masks"], assets["models"], assets["vnet"], assets["cp"]
    xmu, xsd, ymu, ysd = assets["xmu"], assets["xsd"], assets["ymu"], assets["ysd"]

    # ---- 留出 seed 3906 上影子运行 ----
    z = np.load(os.path.join(HO, "seed_3906", "long_steps.npz"))
    schema = json.load(open(os.path.join(HO, "seed_3906", "schema.json"), encoding="utf-8"))
    post = z["post"]
    fact = z["factual"]
    applied = z["applied_target"]
    fact_app = z["factual_applied_target"]
    meta = z["metadata"]

    # 组件①：图掩码 FIR 预测（第 0 窗，joint=meta[0,1]）
    i0 = 0
    joint = int(meta[i0, 1])
    config = int(meta[i0, 0])
    ctx = np.array([1., *schema["conditions"][config]["target"][:5], schema["conditions"][config]["height"]])
    kernel = (ctx @ models[joint]).reshape(60, M)
    dose = applied[i0, :, joint] - fact_app[i0, :, joint]
    fir_pred = fir_response(kernel, dose)                      # [60,28]
    truth = post[i0] - fact[i0]
    fir_r2 = float(1 - np.sum((fir_pred[:, [6, 7, 8, 12, 13, 14]] - truth[:, [6, 7, 8, 12, 13, 14]]) ** 2)
                   / max(np.sum((truth[:, [6, 7, 8, 12, 13, 14]] - truth[:, [6, 7, 8, 12, 13, 14]].mean()) ** 2), 1e-12))

    # 组件②：谱监控（E3 结构级：本 episode 位形的 W3 条件化算子谱半径，阈值 0.9）
    A_r_mon = np.einsum("k,kij->ij", ctx, cp.Actx)
    rho_ep = float(np.abs(np.linalg.eigvals(A_r_mon)).max())
    monitor_ok = rho_ep < 0.9
    print("### 组件② 谱监控：ρ(A_r)=%.3f %s（E3 阈值 0.9）" % (rho_ep, "正常" if monitor_ok else "报警"))

    # 组件③：因果先验 → 一步修正（前 8 帧，任务同 W7）
    cond = np.concatenate([(fact[i0, 0] - xmu) / xsd, applied[i0, :N].reshape(-1) / 1.0]).astype(np.float32)
    A_r = np.einsum("k,kij->ij", ctx, cp.Actx)
    r0 = np.abs(np.linalg.eigvals(A_r)).max()
    if r0 > 0.9:
        A_r = A_r * (0.9 / r0)
    du = np.diff(np.concatenate([np.zeros((1, 6)), applied[i0, :N]], axis=0), axis=0)
    acc = np.zeros((N, 28))
    for k in range(N):
        e = du[k] / cp.sd[:6]
        imp = np.zeros((N - k, 28))
        row = cp.B.T @ e
        for l in range(N - k):
            imp[l] = row
            row = row @ A_r
        acc[k:] += imp * cp.sd
    causal_prior = ((acc[:, BODY] - ymu) / ysd).reshape(-1).astype(np.float32)
    eps = np.random.randn(96).astype(np.float32)
    a_init = (1 - SIG) * causal_prior + SIG * eps
    with torch.no_grad():
        v = vnet(torch.from_numpy(cond[None]), torch.from_numpy(a_init[None]))
    a_hat = (a_init - SIG * v.numpy()[0]).reshape(N, 12) * ysd + ymu
    y_true = (post[i0] - fact[i0])[:N, BODY]
    prior_r2 = float(1 - np.sum((causal_prior.reshape(N, 12) * ysd + ymu - y_true) ** 2)
                     / max(np.sum((y_true - y_true.mean()) ** 2), 1e-12))
    corr_r2 = float(1 - np.sum((a_hat - y_true) ** 2) / max(np.sum((y_true - y_true.mean()) ** 2), 1e-12))

    print("### 组件① 图掩码 FIR：pos+att ΔR²=%.4f" % fir_r2)
    print("### 组件② 谱监控：ρ(A_r)=%.3f %s（E3 阈值 0.9）" % (rho_ep, "正常" if monitor_ok else "报警"))
    print("### 组件③ 因果先验 ΔR²=%.4f → 一步修正 ΔR²=%.4f（救援演示）" % (prior_r2, corr_r2))
    print("### DONE")


if __name__ == "__main__":
    main()
