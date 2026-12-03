# -*- coding: utf-8 -*-
"""w7_oswam_2p1.py -- 2.1 W7 OSWAM 配方（因果先验一步动作生成）

协议：results/w7_oswam_2p1/protocol.md（冻结）。
因果先验 = E=Q̃·V 根因脉冲（W3 位形条件化 A_r 递归 + 配对 do-剂量 U_do=applied−fapp）；
学习先验 = AIT PriorNet(h=16)；噪声 = 0。三者共用同一个噪声训练一步流匹配修正器
（σ_r=0.5）。留出 = 3906–3911（旧 W7 对照行来自 w7_heldout_result.json，不改写）。
"""
import json
import os
import sys
import time
from pathlib import Path

import numpy as np
import torch

BASE = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划"
E2 = Path(BASE) / "results" / "causal_yaw90_e2"
HO = Path(BASE) / "results" / "w7_heldout"
CORE = r"C:\Users\Administrator\Downloads\CausalPhi_CVPR\core"
sys.path.insert(0, BASE)
sys.path.insert(0, CORE)

from w7_actiongen import PriorNet, N, SIG, BODY, CH as CH_28  # noqa: E402  只读资产
from module2_control import estimate_corpus_base_matrices_control  # noqa: E402

N_PRIOR_H = 16          # 学习先验/修正器隐层（≈2403 参数，与协议一致）
EPOCHS = 400
LR = 1e-3
BATCH = 256


def fit_corrected_prior(seed_list, train_configs):
    """E 算子资产（协议修订 v2：A_r 行侧矩阵 = (inv(I−G0)@G1)ᵀ，1.4 裁定正确序）。

    镜像 CausalPrior._fit，唯一差异：逐配置一步转移矩阵用正确序
    M = U0@G1（U0=inv(I−G0)），行侧传播矩阵 = Mᵀ；其余（sd、B、上下文回归）一致。
    返回 (Actx [7,28,28], B [6,28], sd [28], mu [28])。
    """
    from collections import defaultdict
    deltas = []
    for s in seed_list:
        z = np.load(E2 / ("seed_%d" % s) / "long_steps.npz")
        delta = z["post"] - z["factual"]
        m = z["metadata"]
        deltas.append(delta[np.isin(m[:, 0], list(train_configs))])
    D = np.concatenate(deltas)
    mu = D.mean(axis=(0, 1))
    sd = D.std(axis=(0, 1)).clip(1e-9)
    B_all = []
    per_cfg = {}
    Cmat = {}
    for s in seed_list:
        z = np.load(E2 / ("seed_%d" % s) / "long_steps.npz")
        delta = z["post"] - z["factual"]
        m = z["metadata"]
        schema = json.load(open(E2 / ("seed_%d" % s) / "schema.json", encoding="utf-8"))
        sel = np.isin(m[:, 0], list(train_configs))
        dmu = delta[sel].mean(axis=(0, 1), keepdims=True)
        dsd = delta[sel].std(axis=(0, 1), keepdims=True).clip(1e-9)
        xs = (delta[sel] - dmu) / dsd
        cmd = z["applied_target"][sel] - z["factual_applied_target"][sel]
        du60 = np.diff(np.concatenate([np.zeros((cmd.shape[0], 1, 6)), cmd], axis=1), axis=1)
        du60 = du60[:, :59] / dsd[0, 0, :6]
        dxx = xs[:, 1:] - xs[:, :-1]
        B_all.append(np.linalg.lstsq(du60.reshape(-1, 6), dxx.reshape(-1, 28), rcond=None)[0])
        for c in train_configs:
            sel_c = np.isin(m[:, 0], [c])
            dc_mu = delta[sel_c].mean(axis=(0, 1), keepdims=True)
            dc_sd = delta[sel_c].std(axis=(0, 1), keepdims=True).clip(1e-9)
            _, _, G0, G1 = estimate_corpus_base_matrices_control(
                torch.from_numpy(((delta[sel_c] - dc_mu) / dc_sd).astype(np.float64)).unsqueeze(-1),
                channel_names=CH_28, lmbda_law=0.05, integrator_prior=True)
            V0 = np.eye(28) - G0.numpy()
            U0 = np.linalg.inv(V0)
            M = U0 @ G1.numpy()                        # 列侧一步转移（正确序）
            per_cfg.setdefault(c, []).append(M.T)      # 行侧传播矩阵 = Mᵀ
            Cmat.setdefault(c, np.array([1.0, *schema["conditions"][c]["target"][:5],
                                         schema["conditions"][c]["height"]]))
    B = np.mean(B_all, axis=0)
    cfg_ids = sorted(per_cfg.keys())
    Amat = np.stack([np.mean(per_cfg[c], axis=0) for c in cfg_ids])
    Cm = np.stack([Cmat[c] for c in cfg_ids])
    Actx = np.zeros((7, 28, 28))
    for i in range(28):
        for j in range(28):
            Actx[:, i, j] = np.linalg.lstsq(Cm, Amat[:, i, j], rcond=None)[0]
    return Actx, B, sd, mu


def load_windows_do(d, seed):
    """返回 (X0, U_applied, U_do, Y, meta, schema)。"""
    z = np.load(d / ("seed_%d" % seed) / "long_steps.npz")
    schema = json.load(open(d / ("seed_%d" % seed) / "schema.json", encoding="utf-8"))
    post = z["post"]
    fact = z["factual"]
    applied = z["applied_target"]
    fapp = z["factual_applied_target"]
    meta = z["metadata"]
    X0, Ua, Ud, Y = [], [], [], []
    for i in range(len(post)):
        X0.append(fact[i, 0])
        Ua.append(applied[i, :N])
        Ud.append(applied[i, :N] - fapp[i, :N])     # 配对 do-剂量（根因脉冲输入）
        Y.append((post[i] - fact[i])[:N, BODY])
    return (np.stack(X0), np.stack(Ua), np.stack(Ud), np.stack(Y), meta, schema)


def delta_r2(pred, true):
    res = pred - true
    den = np.sum((true - true.mean()) ** 2)
    return float(1 - np.sum(res ** 2) / max(den, 1e-12))


def causal_prior_vec(assets, ctx, U_do):
    """E=Q̃·V 根因脉冲（修订 v2：A_r 为正确序行侧矩阵；du 取 do-剂量增量）。"""
    Actx, B, sd, _mu = assets
    A_r = np.einsum("k,kij->ij", ctx, Actx)
    rho = np.abs(np.linalg.eigvals(A_r)).max()
    if rho > 0.9:
        A_r = A_r * (0.9 / rho)
    du = np.diff(np.concatenate([np.zeros((1, 6)), U_do], axis=0), axis=0)
    acc = np.zeros((N, 28))
    for k in range(N):
        e = du[k] / sd[:6]
        imp = np.zeros((N - k, 28))
        row = B.T @ e
        for l in range(N - k):
            imp[l] = row
            row = row @ A_r
        acc[k:] += imp * sd
    return acc[:, BODY]


def train_model(net, cond, y, epochs=EPOCHS, lr=LR, batch=BATCH):
    T = torch.from_numpy(cond)
    Yt = torch.from_numpy(y)
    opt = torch.optim.Adam(net.parameters(), lr=lr)
    for _ in range(epochs):
        net.train()
        perm = torch.randperm(len(T))
        for i in range(0, len(T), batch):
            b = perm[i:i + batch]
            a = net(T[b], torch.zeros(len(b), 96))
            loss = ((a - Yt[b]) ** 2).mean()
            opt.zero_grad()
            loss.backward()
            opt.step()
    net.eval()
    return net


def train_corrector(net, cond, y, epochs=EPOCHS, lr=LR, batch=BATCH):
    T = torch.from_numpy(cond)
    Yt = torch.from_numpy(y)
    opt = torch.optim.Adam(net.parameters(), lr=lr)
    for _ in range(epochs):
        net.train()
        perm = torch.randperm(len(T))
        for i in range(0, len(T), batch):
            b = perm[i:i + batch]
            eps = torch.randn(len(b), 96)
            a_init = SIG * eps                                # 噪声先验训练（先验无关约定）
            v_tgt = (a_init - Yt[b]) / SIG
            loss = ((net(T[b], a_init) - v_tgt) ** 2).mean()
            opt.zero_grad()
            loss.backward()
            opt.step()
    net.eval()
    return net


def main():
    torch.manual_seed(0)
    np.random.seed(0)
    out = Path(BASE) / "results" / "w7_oswam_2p1"
    # ---- 训练数据（1106+1107 configs 0-39）----
    tr = []
    for s in (1106, 1107):
        X0, Ua, Ud, Y, meta, schema = load_windows_do(E2, s)
        sel = np.isin(meta[:, 0], list(range(40)))
        tr.append((X0[sel], Ua[sel], Ud[sel], Y[sel], meta[sel], schema))
    Xall = np.concatenate([t[0] for t in tr])
    Ua_all = np.concatenate([t[1] for t in tr])
    Yall = np.concatenate([t[3] for t in tr])
    xmu, xsd = Xall.mean(0), Xall.std(0).clip(1e-9)
    ymu, ysd = Yall.reshape(-1, 12).mean(0), Yall.reshape(-1, 12).std(0).clip(1e-9)
    cond_tr = np.concatenate([(Xall - xmu) / xsd, Ua_all.reshape(len(Ua_all), -1)], axis=1).astype(np.float32)
    y_tr = ((Yall - ymu) / ysd).reshape(len(Yall), -1).astype(np.float32)

    # ---- 学习先验（AIT，h=16）----
    t0 = time.perf_counter()
    pnet = train_model(PriorNet(h=N_PRIOR_H), cond_tr, y_tr)
    learned_train_wall = time.perf_counter() - t0
    # ---- 共享修正器（噪声先验训练，h=16）----
    t0 = time.perf_counter()
    vnet = train_corrector(PriorNet(h=N_PRIOR_H), cond_tr, y_tr)
    corrector_train_wall = time.perf_counter() - t0

    # ---- 因果先验资产（修订 v2：正确序 (inv(I−G0)@G1)ᵀ + W3 条件化 Actx）----
    prior_assets = fit_corrected_prior([1106, 1107], list(range(40)))

    def eval_seed(seed):
        X0v, Uav, Udv, Yv, metav, schv = load_windows_do(HO, seed)
        ctxs = [np.array([1.0, *schv["conditions"][int(m)]["target"][:5],
                          schv["conditions"][int(m)]["height"]]) for m in metav[:, 0]]
        rows = {}
        for name in ("causal", "learned", "noise"):
            preds, lats = [], []
            for i in range(len(X0v)):
                cond = np.concatenate([(X0v[i] - xmu) / xsd,
                                       Uav[i].reshape(-1)]).astype(np.float32)
                t0 = time.perf_counter()
                if name == "causal":
                    prior = ((causal_prior_vec(prior_assets, ctxs[i], Udv[i]) - ymu) / ysd).reshape(-1).astype(np.float32)
                elif name == "learned":
                    with torch.no_grad():
                        prior = pnet(torch.from_numpy(cond[None]),
                                     torch.zeros(1, 96)).numpy()[0]
                else:
                    prior = np.zeros(96, dtype=np.float32)
                eps = np.random.randn(96).astype(np.float32)
                a_init = (1 - SIG) * prior + SIG * eps
                with torch.no_grad():
                    v = vnet(torch.from_numpy(cond[None]), torch.from_numpy(a_init[None]))
                a_hat = (a_init - SIG * v.numpy()[0]).reshape(N, 12) * ysd + ymu
                lats.append((time.perf_counter() - t0) * 1000.0)
                preds.append(a_hat)
            preds = np.stack(preds)
            rows[name] = dict(r2=delta_r2(preds, Yv),
                              mae=float(np.abs(preds - Yv).mean()),
                              lat_p50_ms=float(np.percentile(lats, 50)),
                              lat_p95_ms=float(np.percentile(lats, 95)))
        return rows

    per_seed = {}
    for seed in (3906, 3907, 3908, 3909, 3910, 3911):
        per_seed[seed] = eval_seed(seed)
        print("seed", seed, " | ".join(
            "%s r2=%.4f (p95 %.3f ms)" % (k, v["r2"], v["lat_p95_ms"])
            for k, v in per_seed[seed].items()), flush=True)
    agg = {k: dict(r2=float(np.mean([per_seed[s][k]["r2"] for s in per_seed])),
                   mae=float(np.mean([per_seed[s][k]["mae"] for s in per_seed])),
                   lat_p50_ms=float(np.mean([per_seed[s][k]["lat_p50_ms"] for s in per_seed])),
                   lat_p95_ms=float(np.mean([per_seed[s][k]["lat_p95_ms"] for s in per_seed])))
           for k in ("causal", "learned", "noise")}
    gate1 = bool(agg["causal"]["r2"] >= agg["learned"]["r2"])
    gate2 = bool(min(agg["causal"]["r2"], agg["learned"]["r2"]) >= agg["noise"]["r2"] + 0.05)
    old = json.load(open(HO / "w7_heldout_result.json", encoding="utf-8"))
    report = dict(task="2.1 W7 OSWAM recipe v2 (E=Q̃·V root-cause pulse, corrected operator order, shared one-step flow corrector)",
                  protocol="results/w7_oswam_2p1/protocol.md（含修订 v2：算子序 1.4 裁定）",
                  version=2,
                  v1_archived="results/w7_oswam_2p1/result_v1_wrongorder.json（旧 CausalPrior G1@U0 错序，归档不作判据）",
                  recipe=dict(E="A_r 行侧 = (inv(I−G0)@G1)ᵀ（1.4 裁定正确序，逐配置重拟合 Actx）；"
                                 "脉冲递归 H_{k+1}=H_k·A_r(ctx)；输入=配对 do-剂量 U_do=applied−fapp",
                              sigma_r=SIG, shared_corrector="PriorNet(h=16) 噪声先验训练（先验无关）",
                              learned_prior="PriorNet(h=16) AIT", corrector_epochs=EPOCHS,
                              prior_epochs=EPOCHS, lr=LR,
                              corrector_train_wall_s=float(corrector_train_wall),
                              learned_train_wall_s=float(learned_train_wall)),
                  heldout_per_seed={str(k): v for k, v in per_seed.items()},
                  agg=agg, gate1_causal_ge_learned=gate1, gate2_min_ge_noise_plus_0p05=gate2,
                  old_w7_rows=dict(note="旧 W7（per-prior 修正器）对照行，冻结不改写",
                                   agg=old["agg"], gate1=old["gate1"], gate2=old["gate2"]),
                  latency_note="40–140 ms 同量级判据按协议如实报告（实测远低于 40 ms，不凑数）",
                  honest=dict(old_negative_result="旧 causal 0.695 < learned 0.799 是出发点，"
                                                  "本协议以共享修正器口径重新对照，不改写旧行"))
    (out / "result.json").write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    print(json.dumps(dict(agg=agg, gate1=gate1, gate2=gate2), ensure_ascii=False, indent=2))
    print("DONE")


if __name__ == "__main__":
    main()
