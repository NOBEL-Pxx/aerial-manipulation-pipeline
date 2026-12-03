# -*- coding: utf-8 -*-
"""w7_heldout_eval.py -- W7 冻结留出评价（seed 3906-3911）

训练（1106+1107 configs 0-39）→ 冻结三先验+各自修正器 → 全新留出 seed 评价。
与 w7_actiongen.py 同一套实现约定；只换数据目录。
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
from w7_actiongen import PriorNet, CausalPrior, N, SIG, BODY, CH  # noqa: E402


def load_windows_dir(d, seed):
    z = np.load(os.path.join(d, "seed_%d" % seed, "long_steps.npz"))
    post = z["post"]
    fact = z["factual"]
    applied = z["applied_target"]
    meta = z["metadata"]
    X0, U, Y = [], [], []
    for i in range(len(post)):
        X0.append(fact[i, 0])
        U.append(applied[i, :N])
        Y.append((post[i] - fact[i])[:N, BODY])
    return np.stack(X0), np.stack(U), np.stack(Y), meta


def delta_r2(pred, true):
    res = pred - true
    den = np.sum((true - true.mean()) ** 2)
    return float(1 - np.sum(res ** 2) / max(den, 1e-12))


def main():
    torch.manual_seed(0)
    np.random.seed(0)
    # 训练数据（1106+1107 configs 0-39）
    tr_X, tr_U, tr_Y, tr_M = [], [], [], []
    for s in (1106, 1107):
        X0, U, Y, meta = load_windows_dir(E2, s)
        tr_X.append(X0)
        tr_U.append(U)
        tr_Y.append(Y)
        tr_M.append(meta)
    Xall = np.concatenate(tr_X)
    Uall = np.concatenate(tr_U)
    Yall = np.concatenate(tr_Y)
    xmu, xsd = Xall.mean(0), Xall.std(0).clip(1e-9)
    ymu, ysd = Yall.reshape(-1, 12).mean(0), Yall.reshape(-1, 12).std(0).clip(1e-9)
    cond_tr = np.concatenate([(Xall - xmu) / xsd, Uall.reshape(len(Uall), -1) / 1.0], axis=1).astype(np.float32)
    y_tr = ((Yall - ymu) / ysd).reshape(len(Yall), -1).astype(np.float32)
    T = torch.from_numpy(cond_tr)
    Yt = torch.from_numpy(y_tr)

    def train_corrector(prior_mat):
        net = PriorNet(h=32)
        opt = torch.optim.Adam(net.parameters(), lr=1e-3)
        Pm = torch.from_numpy(prior_mat.astype(np.float32))
        for epoch in range(400):
            net.train()
            perm = torch.randperm(len(T))
            for i in range(0, len(T), 256):
                b = perm[i:i + 256]
                eps = torch.randn(len(b), 96)
                a_init = (1 - SIG) * Pm[b] + SIG * eps
                v_tgt = (a_init - Yt[b]) / SIG
                loss = ((net(T[b], a_init) - v_tgt) ** 2).mean()
                opt.zero_grad()
                loss.backward()
                opt.step()
        net.eval()
        return net

    pnet = PriorNet(h=32)
    opt2 = torch.optim.Adam(pnet.parameters(), lr=1e-3)
    for epoch in range(400):
        pnet.train()
        perm = torch.randperm(len(T))
        for i in range(0, len(T), 256):
            b = perm[i:i + 256]
            loss = ((pnet(T[b], torch.zeros(len(b), 96)) - Yt[b]) ** 2).mean()
            opt2.zero_grad()
            loss.backward()
            opt2.step()
    pnet.eval()

    cp = CausalPrior([1106, 1107], list(range(40)))

    def causal_vec_batch(X0b, Ub, Mb):
        out = []
        for i in range(len(X0b)):
            si = int(Mb[i, 3])
            ctx = None
            for si2 in (0, 1):
                pass
        return None

    # 训练先验矩阵（种子索引随行）
    tr_M_aug = np.concatenate([np.c_[tr_M[0], np.full(len(tr_M[0]), 0)],
                               np.c_[tr_M[1], np.full(len(tr_M[1]), 1)]], axis=0)
    sch = [json.load(open(os.path.join(E2, "seed_%d" % s, "schema.json"), encoding="utf-8")) for s in (1106, 1107)]

    def causal_row(i, X0b, Ub, Mb):
        si = int(Mb[i, 3])
        ctx = np.array([1., *sch[si]["conditions"][int(Mb[i, 0])]["target"][:5],
                        sch[si]["conditions"][int(Mb[i, 0])]["height"]])
        A_r = np.einsum("k,kij->ij", ctx, cp.Actx)
        rho = np.abs(np.linalg.eigvals(A_r)).max()
        if rho > 0.9:
            A_r = A_r * (0.9 / rho)
        du = np.diff(np.concatenate([np.zeros((1, 6)), Ub[i]], axis=0), axis=0)
        acc = np.zeros((N, 28))
        for k in range(N):
            e = du[k] / cp.sd[:6]
            imp = np.zeros((N - k, 28))
            row = cp.B.T @ e
            for l in range(N - k):
                imp[l] = row
                row = row @ A_r
            acc[k:] += imp * cp.sd
        return ((acc[:, BODY] - ymu) / ysd).reshape(-1)

    causal_tr = np.stack([causal_row(i, Xall, Uall, tr_M_aug) for i in range(len(Xall))]).astype(np.float32)
    learned_tr = pnet(T, torch.zeros(len(T), 96)).detach().numpy().astype(np.float32)
    noise_tr = np.zeros((len(T), 96), dtype=np.float32)
    v_causal = train_corrector(causal_tr)
    v_learned = train_corrector(learned_tr)
    v_noise = train_corrector(noise_tr)

    def prior_fns(d, seed, X0v, Uv, metav, schv):
        def causal_prior_vec(i, cond):
            ctx = np.array([1., *schv["conditions"][int(metav[i, 0])]["target"][:5],
                            schv["conditions"][int(metav[i, 0])]["height"]])
            A_r = np.einsum("k,kij->ij", ctx, cp.Actx)
            rho = np.abs(np.linalg.eigvals(A_r)).max()
            if rho > 0.9:
                A_r = A_r * (0.9 / rho)
            du = np.diff(np.concatenate([np.zeros((1, 6)), Uv[i]], axis=0), axis=0)
            acc = np.zeros((N, 28))
            for k in range(N):
                e = du[k] / cp.sd[:6]
                imp = np.zeros((N - k, 28))
                row = cp.B.T @ e
                for l in range(N - k):
                    imp[l] = row
                    row = row @ A_r
                acc[k:] += imp * cp.sd
            return ((acc[:, BODY] - ymu) / ysd).reshape(-1).astype(np.float32)

        def learned_prior(i, cond):
            with torch.no_grad():
                return pnet(torch.from_numpy(cond[None]), torch.zeros(1, 96)).numpy()[0]

        def noise_prior(i, cond):
            return np.zeros(96, dtype=np.float32)

        return causal_prior_vec, learned_prior, noise_prior

    def correct(net, cond, a_prior):
        eps = np.random.randn(96).astype(np.float32)
        a_init = (1 - SIG) * a_prior + SIG * eps
        with torch.no_grad():
            v = net(torch.from_numpy(cond[None]), torch.from_numpy(a_init[None]))
        return a_init - SIG * v.numpy()[0]

    def eval_seed(seed):
        X0v, Uv, Yv, metav = load_windows_dir(HO, seed)
        schv = json.load(open(os.path.join(HO, "seed_%d" % seed, "schema.json"), encoding="utf-8"))
        f_c, f_l, f_n = prior_fns(HO, seed, X0v, Uv, metav, schv)
        rows = {}
        for name, fn, net in [("noise", f_n, v_noise), ("learned", f_l, v_learned), ("causal", f_c, v_causal)]:
            preds = []
            t0 = time.perf_counter()
            for i in range(len(X0v)):
                cond = np.concatenate([(X0v[i] - xmu) / xsd, Uv[i].reshape(-1) / 1.0]).astype(np.float32)
                a_hat = correct(net, cond, fn(i, cond))
                preds.append(a_hat)
            dt = (time.perf_counter() - t0) / len(X0v) * 1000
            preds = np.stack(preds).reshape(-1, N, 12) * ysd + ymu
            rows[name] = dict(r2=delta_r2(preds, Yv), mae=float(np.abs(preds - Yv).mean()), ms=dt)
        return rows

    out = {}
    for seed in (3906, 3907, 3908, 3909, 3910, 3911):
        out[seed] = eval_seed(seed)
        print("### seed %d: %s" % (seed, " | ".join(
            "%s ΔR²=%.4f (%.2fms)" % (k, v["r2"], v["ms"]) for k, v in out[seed].items())))

    agg = {k: dict(r2=float(np.mean([out[s][k]["r2"] for s in out])),
                   mae=float(np.mean([out[s][k]["mae"] for s in out])))
           for k in ["noise", "learned", "causal"]}
    print("### 留出平均：noise=%.4f learned=%.4f causal=%.4f" % (
        agg["noise"]["r2"], agg["learned"]["r2"], agg["causal"]["r2"]))
    gate1 = agg["causal"]["r2"] >= agg["learned"]["r2"]
    gate2 = min(agg["causal"]["r2"], agg["learned"]["r2"]) >= agg["noise"]["r2"] + 0.05
    print("### 门槛：causal≥learned=%s | 两者≥noise+0.05=%s" % (gate1, gate2))
    with open(os.path.join(HO, "w7_heldout_result.json"), "w", encoding="utf-8") as f:
        json.dump(dict(per_seed={str(k): v for k, v in out.items()}, agg=agg,
                       gate1=gate1, gate2=gate2), f, indent=2, ensure_ascii=False)
    print("### 已存 w7_heldout_result.json")
    print("### DONE")


if __name__ == "__main__":
    main()
