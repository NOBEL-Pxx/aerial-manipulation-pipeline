# -*- coding: utf-8 -*-
"""w7_actiongen.py -- W7 三先验一步动作生成（开发版，预注册协议见 research/W7_*_预注册计划）

任务：给定初始状态 x0(28) 与未来 8 帧臂目标轨迹 u(8×6)，
     生成机体响应块 Δ(8×12：位置/速度/Euler/角速度)。

三先验（各配各自冻结修正器，只换初始化来源）：
  causal  : (V,U)+B 响应模拟（W3 上下文条件化边权 + B 输入映射），随位形条件化
  learned : AIT 式小 MLP（≈2403 参数）直接回归先验
  noise   : 零先验
修正器：一步流匹配。a_init = (1-σ_r)·ā + σ_r·ε（σ_r=0.5，ε~N(0,I)），
        â = a_init − σ_r·v_θ(a_init, cond)；v_θ 按先验分别训练（causal/learned/noise
        各一个冻结修正器，w7_heldout_eval.py 同口径），另有共享噪声修正器作对照行；
        推理时各先验用各自的修正器。v_θ 与 learned 先验同结构（76+96 → 16 → 96）。

划分（开发）：train = seed1106+1107 configs 0-39；dev-val = seed1108 全部 50 configs。
留出 = 全新 seed（3906-3911，采集器另行启动）。
门槛（预注册）：val 上 causal ΔR² ≥ learned 且两者 ≥ noise + 0.05；留出复核后报三行表。
"""
import os
import sys
import json
import time
import numpy as np
import torch
import torch.nn as nn

BASE = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划"
E2 = os.path.join(BASE, "results", "causal_yaw90_e2")
CORE = r"C:\Users\Administrator\Downloads\CausalPhi_CVPR\core"
sys.path.insert(0, BASE)
sys.path.insert(0, CORE)

from module2_control import estimate_corpus_base_matrices_control  # noqa: E402

CH = ["joint_pan", "joint_lift", "joint_elbow", "joint_wrist_flex", "joint_wrist_roll",
      "joint_gripper", "pos_x", "pos_y", "pos_z", "vel_x", "vel_y", "vel_z",
      "roll", "pitch", "yaw", "rate_x", "rate_y", "rate_z",
      "com_x", "com_y", "com_z", "torque_x", "torque_y", "torque_z",
      "rotor_0", "rotor_1", "rotor_2", "rotor_3"]
BODY = [6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17]   # 12 机体通道
N = 8
SIG = 0.5


def load_windows(seed):
    z = np.load(os.path.join(E2, "seed_%d" % seed, "long_steps.npz"))
    schema = json.load(open(os.path.join(E2, "seed_%d" % seed, "schema.json"), encoding="utf-8"))
    post = z["post"]
    fact = z["factual"]
    applied = z["applied_target"]
    fapp = z["factual_applied_target"]
    meta = z["metadata"]
    X0, U, Y = [], [], []
    for i in range(len(post)):
        X0.append(fact[i, 0])
        U.append(applied[i, :N])                       # 8×6 施加命令
        Y.append((post[i] - fact[i])[:N, BODY])        # 8×12 响应
    return (np.stack(X0), np.stack(U), np.stack(Y), meta)


def delta_r2(pred, true):
    res = pred - true
    den = np.sum((true - true.mean()) ** 2)
    return float(1 - np.sum(res ** 2) / max(den, 1e-12))


class PriorNet(nn.Module):
    """AIT 式先验 / 修正器共用的小网络（~2400 参数级）。"""
    def __init__(self, h=16):
        super().__init__()
        self.net = nn.Sequential(nn.Linear(76 + 96, h), nn.ReLU(), nn.Linear(h, 96))

    def forward(self, cond, a):
        return self.net(torch.cat([cond, a], dim=-1))


class CausalPrior:
    """W3 条件化 (V,U) + B 输入映射的响应模拟。"""
    def __init__(self, seed_list, train_configs):
        self.mu = None
        self.sd = None
        self.Actx = None   # [7, M, M] 上下文线性 A_r 系数
        self.B = None      # [6, M] 全局输入映射（标准化空间）
        self.C = None      # [n, 7] 各训练配置上下文
        self._fit(seed_list, train_configs)

    def _fit(self, seeds, cfgs):
        # 标准化尺度来自**响应 Δ**（post−factual），不是初始状态——初始状态在
        # gripper/rate 通道上几乎零方差，用它会除零爆炸（已定位的 bug）。
        deltas = []
        for s in seeds:
            z = np.load(os.path.join(E2, "seed_%d" % s, "long_steps.npz"))
            delta = z["post"] - z["factual"]
            m = z["metadata"]
            deltas.append(delta[np.isin(m[:, 0], list(cfgs))])
        D = np.concatenate(deltas)
        self.mu = D.mean(axis=(0, 1))
        self.sd = D.std(axis=(0, 1)).clip(1e-9)
        self.ymu = self.ymu if hasattr(self, "ymu") else None

        # B：命令增量 -> 标准化状态增量（全局，训练配置；用 60 步数据最小二乘）
        B_all = []
        for s in seeds:
            z = np.load(os.path.join(E2, "seed_%d" % s, "long_steps.npz"))
            delta = z["post"] - z["factual"]
            m = z["metadata"]
            sel = np.isin(m[:, 0], list(cfgs))
            dmu = delta[sel].mean(axis=(0, 1), keepdims=True)
            dsd = delta[sel].std(axis=(0, 1), keepdims=True).clip(1e-9)
            xs = (delta[sel] - dmu) / dsd                       # [n,60,28]
            cmd = z["applied_target"][sel] - z["factual_applied_target"][sel]
            du60 = np.diff(np.concatenate([np.zeros((cmd.shape[0], 1, 6)), cmd], axis=1), axis=1)
            du60 = du60[:, :59] / dsd[0, 0, :6]
            dxx = xs[:, 1:] - xs[:, :-1]
            B_all.append(np.linalg.lstsq(du60.reshape(-1, 6), dxx.reshape(-1, 28), rcond=None)[0])
        self.B = np.mean(B_all, axis=0)                          # [6,28]

        # W3 条件化 A_r：逐配置辨识（训练配置）→ 上下文线性边权
        from collections import defaultdict
        per_cfg = {}
        for s in seeds:
            z = np.load(os.path.join(E2, "seed_%d" % s, "long_steps.npz"))
            delta = z["post"] - z["factual"]
            m = z["metadata"]
            schema = json.load(open(os.path.join(E2, "seed_%d" % s, "schema.json"), encoding="utf-8"))
            ctx = {c: np.array([1., *cond["target"][:5], cond["height"]])
                   for c, cond in enumerate(schema["conditions"])}
            for c in cfgs:
                sel = np.isin(m[:, 0], [c])
                dmu = delta[sel].mean(axis=(0, 1), keepdims=True)
                dsd = delta[sel].std(axis=(0, 1), keepdims=True).clip(1e-9)
                R0, R1, G0, G1 = estimate_corpus_base_matrices_control(
                    torch.from_numpy(((delta[sel] - dmu) / dsd).astype(np.float64)).unsqueeze(-1),
                    channel_names=CH, lmbda_law=0.05, integrator_prior=True)
                V0 = np.eye(28) - G0.numpy()
                U0 = np.linalg.inv(V0)
                A_r = (-(-G1.numpy())) @ U0                    # 行侧一步转移
                per_cfg.setdefault(c, []).append(A_r)
                self.C = self.C if self.C is not None else np.zeros((0, 7))
        # 多 seed 平均同一 config 的 A_r，然后上下文回归
        cfg_ids = sorted(per_cfg.keys())
        Amat = np.stack([np.mean(per_cfg[c], axis=0) for c in cfg_ids])       # [C,28,28]
        Cmat = np.stack([ctx[c] for c in cfg_ids])
        self.Actx = np.zeros((7, 28, 28))
        for i in range(28):
            for j in range(28):
                self.Actx[:, i, j] = np.linalg.lstsq(Cmat, Amat[:, i, j], rcond=None)[0]
        self.cfg_ids = cfg_ids
        self.Cmat = Cmat


def main():
    torch.manual_seed(0)
    np.random.seed(0)
    # ---- 数据 ----
    tr_X, tr_U, tr_Y, tr_M = [], [], [], []
    for s in (1106, 1107):
        X0, U, Y, meta = load_windows(s)
        tr_X.append(X0)
        tr_U.append(U)
        tr_Y.append(Y)
        tr_M.append(meta)
    X0v, Uv, Yv, metav = load_windows(1108)
    schema = json.load(open(os.path.join(E2, "seed_1108", "schema.json"), encoding="utf-8"))
    val_ctx = {int(m): np.array([1., *schema["conditions"][int(m)]["target"][:5],
                                 schema["conditions"][int(m)]["height"]])
               for m in set(metav[:, 0].astype(int))}
    tr_ctx = {}
    for si, s in enumerate((1106, 1107)):
        sch = json.load(open(os.path.join(E2, "seed_%d" % s, "schema.json"), encoding="utf-8"))
        for m in set(tr_M[si][:, 0].astype(int)):
            tr_ctx[(si, int(m))] = np.array([1., *sch["conditions"][int(m)]["target"][:5],
                                             sch["conditions"][int(m)]["height"]])

    # 标准化（训练集）
    Xall = np.concatenate(tr_X)
    Uall = np.concatenate(tr_U)
    Yall = np.concatenate(tr_Y)
    xmu, xsd = Xall.mean(0), Xall.std(0).clip(1e-9)
    ymu, ysd = Yall.reshape(-1, 12).mean(0), Yall.reshape(-1, 12).std(0).clip(1e-9)
    cond_tr = np.concatenate([(Xall - xmu) / xsd, Uall.reshape(len(Uall), -1) / 1.0], axis=1).astype(np.float32)
    y_tr = ((Yall - ymu) / ysd).reshape(len(Yall), -1).astype(np.float32)

    # ---- 修正器训练（按先验分别训练；同结构/同 σ_r/同 epoch；另训共享噪声修正器作对照行）----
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

    # learned 先验网络
    pnet = PriorNet(h=32)
    opt2 = torch.optim.Adam(pnet.parameters(), lr=1e-3)
    for epoch in range(400):
        pnet.train()
        perm = torch.randperm(len(T))
        for i in range(0, len(T), 256):
            b = perm[i:i + 256]
            a = pnet(T[b], torch.zeros(len(b), 96))
            loss = ((a - Yt[b]) ** 2).mean()
            opt2.zero_grad()
            loss.backward()
            opt2.step()
    pnet.eval()

    # 因果先验对象与训练/验证先验矩阵
    cp = CausalPrior([1106, 1107], list(range(40)))

    def causal_vec_batch(X0b, Ub, Mb):
        out = []
        for i in range(len(X0b)):
            si = Mb[i, 3]                       # 预填种子索引（见下）
            ctx = tr_ctx[(si, int(Mb[i, 0]))]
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
            out.append(((acc[:, BODY] - ymu) / ysd).reshape(-1))
        return np.stack(out).astype(np.float32)

    # 训练先验矩阵：合并两 seed 的窗口（种子索引随行）
    tr_M_aug = np.concatenate([np.c_[tr_M[0], np.full(len(tr_M[0]), 0)],
                               np.c_[tr_M[1], np.full(len(tr_M[1]), 1)]], axis=0)
    Xall_aug = np.concatenate(tr_X)
    Uall_aug = np.concatenate(tr_U)
    causal_tr = causal_vec_batch(Xall_aug, Uall_aug, tr_M_aug)
    learned_tr = pnet(T, torch.zeros(len(T), 96)).detach().numpy().astype(np.float32)
    noise_tr = np.zeros((len(T), 96), dtype=np.float32)

    v_causal = train_corrector(causal_tr)
    v_learned = train_corrector(learned_tr)
    v_noise = train_corrector(noise_tr)

    # ---- 验证集三先验 + 各自一步修正（另报共享噪声修正器对照）----
    def causal_prior_vec(i, cond):
        m = int(metav[i, 0])
        ctx = val_ctx[m]
        A_r = np.einsum("k,kij->ij", ctx, cp.Actx)
        rho = np.abs(np.linalg.eigvals(A_r)).max()
        if rho > 0.9:
            A_r = A_r * (0.9 / rho)
        du = np.diff(np.concatenate([np.zeros((1, 6)), Uv[i]], axis=0), axis=0)
        out = np.zeros((N, 28))
        for k in range(N):
            e = du[k] / cp.sd[:6]
            imp = np.zeros((N - k, 28))
            row = cp.B.T @ e
            for l in range(N - k):
                imp[l] = row
                row = row @ A_r
            out[k:] += imp * cp.sd
        y = out[:, BODY]
        return ((y - ymu) / ysd).reshape(-1).astype(np.float32)

    def prior_learned(i, cond):
        with torch.no_grad():
            return pnet(torch.from_numpy(cond[None]), torch.zeros(1, 96)).numpy()[0]

    def prior_noise(i, cond):
        return np.zeros(96, dtype=np.float32)

    def correct(net, cond, a_prior):
        eps = np.random.randn(96).astype(np.float32)
        a_init = (1 - SIG) * a_prior + SIG * eps
        with torch.no_grad():
            v = net(torch.from_numpy(cond[None]), torch.from_numpy(a_init[None]))
        return a_init - SIG * v.numpy()[0]

    def eval_prior(name, prior_fn, net):
        preds = []
        t0 = time.perf_counter()
        for i in range(len(X0v)):
            cond = np.concatenate([(X0v[i] - xmu) / xsd, Uv[i].reshape(-1) / 1.0]).astype(np.float32)
            a_prior = prior_fn(i, cond)
            a_hat = correct(net, cond, a_prior)
            preds.append(a_hat)
        dt = (time.perf_counter() - t0) / len(X0v) * 1000
        preds = np.stack(preds).reshape(-1, N, 12) * ysd + ymu
        return delta_r2(preds, Yv), float(np.abs(preds - Yv).mean()), dt

    res = {}
    for name, fn, net in [("noise", prior_noise, v_noise),
                          ("learned", prior_learned, v_learned),
                          ("causal", causal_prior_vec, v_causal)]:
        r2, mae, dt = eval_prior(name, fn, net)
        res[name] = dict(r2=r2, mae=mae, ms=dt)
        print("### [%s] 自有修正器 ΔR²=%.4f MAE=%.4f 推理=%.2fms" % (name, r2, mae, dt))

    # 无修正器的裸先验
    def raw_prior(name, fn):
        preds = []
        for i in range(len(X0v)):
            cond = np.concatenate([(X0v[i] - xmu) / xsd, Uv[i].reshape(-1) / 1.0]).astype(np.float32)
            a = fn(i, cond)
            preds.append(a)
        preds = np.stack(preds).reshape(-1, N, 12) * ysd + ymu
        return delta_r2(preds, Yv)

    print("### 裸先验（无修正）：learned=%.4f causal=%.4f noise=%.4f" % (
        raw_prior("learned", prior_learned), raw_prior("causal", causal_prior_vec),
        raw_prior("noise", prior_noise)))

    # 共享噪声修正器对照（先验无关修正器用于所有先验）
    for name, fn in [("learned", prior_learned), ("causal", causal_prior_vec)]:
        r2, mae, dt = eval_prior(name + "_shared", fn, v_noise)
        print("### [%s 用共享噪声修正器] ΔR²=%.4f MAE=%.4f" % (name, r2, mae))

    gate1 = res["causal"]["r2"] >= res["learned"]["r2"]
    gate2 = min(res["causal"]["r2"], res["learned"]["r2"]) >= res["noise"]["r2"] + 0.05
    print("### 门槛（自有修正器）：causal≥learned=%s | 两者≥noise+0.05=%s" % (gate1, gate2))
    print("### DONE")


if __name__ == "__main__":
    main()
