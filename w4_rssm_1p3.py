# -*- coding: utf-8 -*-
"""w4_rssm_1p3.py -- 1.3 W4 闭式 vs 学习式世界模型对照（RSSM 版，三 seed）

协议：results/w4_rssm_1p3/protocol.md（冻结）。
同语料（E1 long_steps，config 0-39 训练 / 40-49 留出 OOD）、同一任务
（一步状态转移 + 60 步开环 rollout）下对照：
  惯性 x_{t+1}=x_t ｜ 闭式 A_r（module2_control 池化配方）｜ 学习式小型 RSSM
（GRU 128 + latent 16，β-VAE 式 KL，20 步窗训练）。
指标：一步 R²（8 组）、rollout R²（h=1/5/15/60）、样本效率 K∈{40,20,10,5}、
结构可解释性（闭式块召回 vs 学习式 Jacobian 机制探针）、参数/墙钟。
"""
import json
import os
import sys
import time
from pathlib import Path

import numpy as np
import torch
import torch.nn as nn

BASE = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划"
E2 = Path(BASE) / "results" / "causal_yaw90_e2"
CORE = r"C:\Users\Administrator\Downloads\CausalPhi_CVPR\core"
sys.path.insert(0, BASE)
sys.path.insert(0, CORE)

from module2_control import estimate_corpus_base_matrices_control  # noqa: E402  闭式配方只读

CH = ["joint_pan", "joint_lift", "joint_elbow", "joint_wrist_flex", "joint_wrist_roll",
      "joint_gripper", "pos_x", "pos_y", "pos_z", "vel_x", "vel_y", "vel_z",
      "roll", "pitch", "yaw", "rate_x", "rate_y", "rate_z",
      "com_x", "com_y", "com_z", "torque_x", "torque_y", "torque_z",
      "rotor_0", "rotor_1", "rotor_2", "rotor_3"]
GROUPS = {"joint": slice(0, 6), "pos": slice(6, 9), "vel": slice(9, 12),
          "att": slice(12, 15), "rate": slice(15, 18), "com": slice(18, 21),
          "torque": slice(21, 24), "rotor": slice(24, 28)}
BLOCKS_6 = [(("torque_x", "torque_y", "torque_z"), ("rate_x", "rate_y", "rate_z")),
            (("rotor_0", "rotor_1", "rotor_2", "rotor_3"), ("rate_x", "rate_y", "rate_z")),
            (("roll", "pitch", "yaw"), ("vel_x", "vel_y", "vel_z")),
            (("joint_pan", "joint_lift", "joint_elbow", "joint_wrist_flex",
              "joint_wrist_roll", "joint_gripper"), ("torque_x", "torque_y", "torque_z")),
            (("com_x", "com_y", "com_z"), ("torque_x", "torque_y", "torque_z")),
            (("torque_x", "torque_y", "torque_z"), ("rate_x", "rate_y", "rate_z"))]
BLOCKS_8 = BLOCKS_6 + [(("rate_x", "rate_y", "rate_z"), ("roll", "pitch", "yaw")),
                       (("vel_x", "vel_y", "vel_z"), ("pos_x", "pos_y", "pos_z"))]
K_VALUES = (40, 20, 10, 5)
HORIZONS = (1, 5, 15, 60)


def group_r2(pred, true, sl):
    p, t = pred[:, :, sl], true[:, :, sl]
    ss = float(((p - t) ** 2).sum())
    den = float(((t - t.mean()) ** 2).sum())
    return 1 - ss / max(den, 1e-12)


def group_r2_mean(pred, true):
    return float(np.mean([group_r2(pred, true, sl) for sl in GROUPS.values()]))


class RSSM(nn.Module):
    """小型 RSSM：GRU(128) 确定性状态 + 16 维高斯潜变量，解码一步转移。"""

    def __init__(self, d=28, h=128, z=16):
        super().__init__()
        self.gru = nn.GRUCell(d, h)
        self.mu_net = nn.Linear(h, z)
        self.logvar_net = nn.Linear(h, z)
        self.dec = nn.Sequential(nn.Linear(h + z, 128), nn.ReLU(), nn.Linear(128, d))

    def forward_window(self, x):
        """x: [T,B,28] → (xhat [T,B,28], mu, logvar) 其中 xhat[t]=x̂_{t+1}。"""
        t_len = x.shape[0]
        h = torch.zeros(x.shape[1], self.gru.hidden_size)
        outs, mus, lvs = [], [], []
        for t in range(t_len):
            h = self.gru(x[t], h)
            mu = self.mu_net(h)
            lv = self.logvar_net(h)
            outs.append(self.dec(torch.cat([h, mu], dim=-1)))
            mus.append(mu)
            lvs.append(lv)
        return torch.stack(outs), torch.stack(mus), torch.stack(lvs)

    def rollout(self, x1, steps):
        """确定性 rollout（z 取均值）：x1 [B,28] → xhat [steps,B,28]（xhat[t]=x̂_{t+1}）。"""
        b = x1.shape[0]
        h = torch.zeros(b, self.gru.hidden_size)
        x = x1
        outs = []
        for _ in range(steps):
            h = self.gru(x, h)
            mu = self.mu_net(h)
            outs.append(self.dec(torch.cat([h, mu], dim=-1)))
            x = outs[-1]
        return torch.stack(outs)

    def one_step(self, x):
        h = self.gru(x, torch.zeros(x.shape[0], self.gru.hidden_size))
        mu = self.mu_net(h)
        return self.dec(torch.cat([h, mu], dim=-1))


def train_rssm(X, epochs=10, updates=60, batch=128, window=20, lr=1e-3, seed=0):
    torch.manual_seed(seed)
    np.random.seed(seed)
    net = RSSM()
    opt = torch.optim.Adam(net.parameters(), lr=lr)
    n = X.shape[0]
    t0 = time.perf_counter()
    for _ in range(epochs):
        net.train()
        for _ in range(updates):
            bi = np.random.randint(0, n, batch)
            ti = np.random.randint(0, 60 - window, batch)
            xs = torch.stack([X[bi[k], ti[k]:ti[k] + window] for k in range(batch)], dim=1)
            xhat, mu, lv = net.forward_window(xs)
            mse = ((xhat[:-1] - xs[1:]) ** 2).mean()   # xhat[t]=x̂_{t+1}，取前 window-1 帧
            kl = 0.5 * (mu.pow(2) + lv.exp() - lv - 1).mean()
            loss = mse + 0.1 * kl
            opt.zero_grad()
            loss.backward()
            opt.step()
    net.eval()
    wall = time.perf_counter() - t0
    return net, wall


def closed_form(train_delta):
    dmu = train_delta.mean(dim=(0, 1), keepdim=True)
    dsd = train_delta.std(dim=(0, 1), keepdim=True).clamp(min=1e-9)
    r0, r1, g0, g1 = estimate_corpus_base_matrices_control(
        ((train_delta - dmu) / dsd).unsqueeze(-1).to(torch.float64),
        channel_names=CH, lmbda_law=0.05, integrator_prior=True)
    v0 = torch.eye(28, dtype=torch.float64) - g0
    u0 = torch.linalg.inv(v0)
    a_r = (-(-g1) @ u0).float()
    return a_r, g1.numpy()


def block_recall(mat, blocks, thr=0.08):
    idx = {c: i for i, c in enumerate(CH)}
    hits, detail = 0, []
    for srcs, dsts in blocks:
        mx = max(abs(mat[idx[s], idx[d]]) for s in srcs for d in dsts)
        detail.append(float(mx))
        hits += int(mx > thr)
    return hits, detail


def jacobian_probe(net, X_te, n_frames=50, seed=1):
    """学习式机制探针：留出帧上一步映射 Jacobian 的块对齐 + 稀疏度。"""
    rng = np.random.default_rng(seed)
    idx = rng.integers(0, X_te.shape[0], n_frames)
    t = rng.integers(0, X_te.shape[1] - 1, n_frames)
    jacs = []
    for k in range(n_frames):
        x = X_te[idx[k], t[k]].unsqueeze(0).requires_grad_(True)
        y = net.one_step(x)
        jac = torch.autograd.functional.jacobian(net.one_step, x)
        jacs.append(jac[0, :, 0, :].abs().numpy())
    j = np.mean(np.stack(jacs), axis=0)
    hits, detail = block_recall(j, BLOCKS_8, thr=0.08)
    sparsity = float(np.mean(np.abs(j) > 0.01))
    return dict(block_hits_8="%d/%d" % (hits, len(BLOCKS_8)), detail=detail,
                sparsity_gt_0p01=sparsity)


def eval_models(X_te, a_r, rssm):
    out = {}
    # 一步
    out["inertia_1step"] = group_r2_mean(X_te[:, :-1], X_te[:, 1:])
    with torch.no_grad():
        out["closed_1step"] = group_r2_mean(X_te[:, :-1] @ a_r.T, X_te[:, 1:])
        preds = torch.stack([rssm.one_step(X_te[n, :-1]) for n in range(X_te.shape[0])])
        out["rssm_1step"] = group_r2_mean(preds, X_te[:, 1:])
        # 60 步开环 rollout
        truth = X_te[:, :60]
        steps = 60
        rssm_ro = rssm.rollout(X_te[:, 0], steps).permute(1, 0, 2)   # [B,60,28]
        powers = [torch.matrix_power(a_r.T, k) for k in range(0, steps)]
        closed_ro = torch.stack([X_te[:, 0] @ pk for pk in powers], dim=1)
        for h in HORIZONS:
            out["closed_rollout_h%d" % h] = group_r2_mean(closed_ro[:, :h], truth[:, :h])
            out["rssm_rollout_h%d" % h] = group_r2_mean(rssm_ro[:, :h], truth[:, :h])
            out["inertia_rollout_h%d" % h] = group_r2_mean(X_te[:, :1].repeat(1, h, 1), truth[:, :h])
    return out


def main():
    out_dir = Path(BASE) / "results" / "w4_rssm_1p3"
    out_dir.mkdir(parents=True, exist_ok=True)
    seeds = (1106, 1107, 1108)
    main_rows = {}
    models = {}
    for seed in seeds:
        z = np.load(E2 / ("seed_%d" % seed) / "long_steps.npz")
        post = torch.from_numpy(z["post"].astype(np.float64))
        meta = z["metadata"]
        mu = post.mean(dim=(0, 1), keepdim=True)
        sd = post.std(dim=(0, 1), keepdim=True).clamp(min=1e-9)
        xs = ((post - mu) / sd).float()
        tr = np.isin(meta[:, 0], list(range(40)))
        te = ~tr
        X_tr, X_te = xs[tr], xs[te]
        delta = post - torch.from_numpy(z["factual"].astype(np.float64))
        a_r, g1 = closed_form(delta[tr])
        rssm, wall = train_rssm(X_tr)
        row = eval_models(X_te, a_r, rssm)
        rec_hits, _ = block_recall(g1, BLOCKS_6)
        row.update(seed=seed, rssm_params=sum(p.numel() for p in rssm.parameters()),
                   rssm_train_wall_s=wall,
                   closed_block_recall_6="%d/%d" % (rec_hits, len(BLOCKS_6)),
                   closed_skeleton_by_construction=2,
                   closed_nnz_g1=int((np.abs(g1) > 0).sum()),
                   learned_jacobian_probe=jacobian_probe(rssm, X_te))
        main_rows[seed] = row
        models["rssm_%d" % seed] = rssm.state_dict()
        print("seed", seed, "| closed_1step %.4f rssm_1step %.4f | closed h60 %.4f rssm h60 %.4f | wall %.1fs"
              % (row["closed_1step"], row["rssm_1step"],
                 row["closed_rollout_h60"], row["rssm_rollout_h60"], wall), flush=True)
    # ---- 样本效率：seed 1106, K∈{40,20,10,5} ----
    z = np.load(E2 / "seed_1106" / "long_steps.npz")
    post = torch.from_numpy(z["post"].astype(np.float64))
    meta = z["metadata"]
    mu = post.mean(dim=(0, 1), keepdim=True)
    sd = post.std(dim=(0, 1), keepdim=True).clamp(min=1e-9)
    xs = ((post - mu) / sd).float()
    te = ~np.isin(meta[:, 0], list(range(40)))
    X_te = xs[te]
    delta = post - torch.from_numpy(z["factual"].astype(np.float64))
    eff_rows = {}
    for k in K_VALUES:
        tr_k = np.isin(meta[:, 0], list(range(k)))
        a_rk, g1k = closed_form(delta[tr_k])
        rssm_k, wall_k = train_rssm(xs[tr_k])
        row = eval_models(X_te, a_rk, rssm_k)
        rec_k, _ = block_recall(g1k, BLOCKS_6)
        row.update(K=k, rssm_train_wall_s=wall_k,
                   closed_block_recall_6="%d/%d" % (rec_k, len(BLOCKS_6)))
        eff_rows[k] = row
        models["rssm_1106_K%d" % k] = rssm_k.state_dict()
        print("K=%2d | closed %.4f rssm %.4f | closed h60 %.4f rssm h60 %.4f | recall %s | wall %.1fs"
              % (k, row["closed_1step"], row["rssm_1step"],
                 row["closed_rollout_h60"], row["rssm_rollout_h60"],
                 row["closed_block_recall_6"], wall_k), flush=True)
    report = dict(task="1.3 W4 closed-form vs learned RSSM comparison",
                  protocol="results/w4_rssm_1p3/protocol.md",
                  main_table={str(k): v for k, v in main_rows.items()},
                  sample_efficiency={str(k): v for k, v in eff_rows.items()},
                  honesty=dict(learned_probe_note="Jacobian 探针在状态一步空间，闭式 G1 在 Δ 响应空间，"
                                                  "两者对齐比较仅为机制探针；不预设学习式不可解释",
                               closed_recipe="module2_control 池化配方（integrator_prior=True），与 v1 同"))
    (out_dir / "result.json").write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    for name, sd_ in models.items():
        torch.save(sd_, out_dir / ("%s.pt" % name))
    print("DONE", flush=True)


if __name__ == "__main__":
    main()
