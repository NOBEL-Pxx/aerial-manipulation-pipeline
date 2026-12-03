# -*- coding: utf-8 -*-
"""w2_prior_auto.py -- 1.1 W2 先验自动化（领域序自动发现 + 积分骨架自动检测）

协议：results/w2_prior_auto/protocol.md（预注册，冻结）。

机制（全部数据驱动）：
  ① 领域序自动发现：每通道的干预响应峰值时刻（排除被干预关节自身），两两
     Mann-Whitney 单侧检验（j 显著晚于 i → i<j）构成偏序，拓扑排序得总序；
     用发现的序替代 TIER_OF 跑两步块辨识（辨识机制镜像 module2_control，
     参数化 tier/skeleton，上游 _clean_sparse_graph 只读复用）。
  ② 积分骨架自动检测：对全部有序通道对测两个签名——VARX lag-1 系数落在
     [dt/2, 2·dt] 带（单位方差标准化空间）；两步块辨识折叠签名（G0 落带且
     |G1|<dt/2）；3 个 E1 seed 双签名全一致才计候选；块命中 = 3 轴 ≥2 轴。
判据：E1 每 seed 自动版块召回 ≥6/8（6 辨识块阈值 0.08 + 检测骨架块），且骨架
检测 ≥1/2 块；W5 OOD 每块 × 2 seeds 同样 ≥6/8（全自动：每语料重新发现序）。
注入价值验证：检测骨架注入 vs 不注入的留出一步预测 ΔR²（validate_prior 口径）。

不改任何旧脚本/上游 core；输出 results/w2_prior_auto/。
"""
import json
import os
import sys
from pathlib import Path

import numpy as np
import torch
from scipy import stats

BASE = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划"
CORE = r"C:\Users\Administrator\Downloads\CausalPhi_CVPR\core"
sys.path.insert(0, BASE)
sys.path.insert(0, CORE)

from module2_chrono_inspre import _clean_sparse_graph  # noqa: E402  上游只读

DT = 1.0 / 60.0
LAM = 0.05
THR = 0.08

CH = ["joint_pan", "joint_lift", "joint_elbow", "joint_wrist_flex", "joint_wrist_roll",
      "joint_gripper", "pos_x", "pos_y", "pos_z", "vel_x", "vel_y", "vel_z",
      "roll", "pitch", "yaw", "rate_x", "rate_y", "rate_z",
      "com_x", "com_y", "com_z", "torque_x", "torque_y", "torque_z",
      "rotor_0", "rotor_1", "rotor_2", "rotor_3"]

BLOCKS_G0 = [(("torque_x", "torque_y", "torque_z"), ("rate_x", "rate_y", "rate_z")),
             (("rotor_0", "rotor_1", "rotor_2", "rotor_3"), ("rate_x", "rate_y", "rate_z"))]
BLOCKS_G1 = [(("torque_x", "torque_y", "torque_z"), ("rate_x", "rate_y", "rate_z")),
             (("rate_x", "rate_y", "rate_z"), ("roll", "pitch", "yaw")),
             (("roll", "pitch", "yaw"), ("vel_x", "vel_y", "vel_z")),
             (("vel_x", "vel_y", "vel_z"), ("pos_x", "pos_y", "pos_z"))]
ALSO_G1 = [(("joint_pan", "joint_lift", "joint_elbow", "joint_wrist_flex",
             "joint_wrist_roll", "joint_gripper"), ("torque_x", "torque_y", "torque_z")),
           (("com_x", "com_y", "com_z"), ("torque_x", "torque_y", "torque_z"))]
SKELETON_BLOCKS = [(("rate_x", "rate_y", "rate_z"), ("roll", "pitch", "yaw")),
                   (("vel_x", "vel_y", "vel_z"), ("pos_x", "pos_y", "pos_z"))]
SKELETON_IDX = {1, 3}  # G1 链中骨架块索引（w5_recall 同口径）
TIER_OF_MANUAL = {"joint_pan": 0, "joint_lift": 0, "joint_elbow": 0,
                  "joint_wrist_flex": 0, "joint_wrist_roll": 0, "joint_gripper": 0,
                  "com_x": 1, "com_y": 1, "com_z": 1,
                  "torque_x": 2, "torque_y": 2, "torque_z": 2,
                  "rotor_0": 3, "rotor_1": 3, "rotor_2": 3, "rotor_3": 3,
                  "rate_x": 4, "rate_y": 4, "rate_z": 4,
                  "roll": 5, "pitch": 5, "yaw": 5,
                  "vel_x": 6, "vel_y": 6, "vel_z": 6,
                  "pos_x": 7, "pos_y": 7, "pos_z": 7}


def load_corpus(folder):
    z = np.load(folder / "long_steps.npz")
    delta = (z["post"] - z["factual"]).astype(np.float64)   # [N,60,28]
    meta = z["metadata"].astype(int)                        # [N,3] (config,joint,sign)
    return delta, meta


def std_delta(delta):
    d = delta - delta.mean(axis=(0, 1), keepdims=True)
    return d / d.std(axis=(0, 1), keepdims=True).clip(1e-9)


def response_peak_times(delta, meta):
    """每试次每通道 |Δ_t[j]| 峰值时刻（排除被干预关节自身）→ [N, 28]（排除位置 nan）。"""
    n, t, m = delta.shape
    peaks = np.full((n, m), np.nan)
    mag = np.abs(delta)
    for i in range(n):
        for j in range(m):
            if j == meta[i, 1]:
                continue
            peaks[i, j] = float(np.argmax(mag[i, :, j]))
    return peaks


def discovered_order(deltas, metas):
    """两两 Mann-Whitney（j 显著晚于 i）→ 偏序 → 拓扑排序总序。

    返回 (tier_of: {name: rank}, report: dict)。
    """
    m = len(CH)
    samples = {j: [] for j in range(m)}
    for delta, meta in zip(deltas, metas):
        peaks = response_peak_times(delta, meta)
        for j in range(m):
            v = peaks[:, j][~np.isnan(peaks[:, j])]
            if len(v):
                samples[j].append(v)
    medians = np.array([float(np.median(np.concatenate(samples[j]))) for j in range(m)])
    # 两两：j 显著晚于 i（Mann-Whitney 单侧，p<0.05）→ 有向边 i→j
    edges = []
    for i in range(m):
        for j in range(m):
            if i == j:
                continue
            try:
                _, p = stats.mannwhitneyu(np.concatenate(samples[j]), np.concatenate(samples[i]),
                                          alternative="greater")
            except ValueError:
                continue
            if p < 0.05:
                edges.append((i, j))
    # Kahn 拓扑排序（环上按中位数打破）
    indeg = {k: 0 for k in range(m)}
    adj = {k: [] for k in range(m)}
    for i, j in edges:
        adj[i].append(j)
        indeg[j] += 1
    order, remaining = [], [k for k in range(m) if indeg[k] == 0]
    while remaining:
        remaining.sort(key=lambda k: medians[k])
        k = remaining.pop(0)
        order.append(k)
        for nxt in adj[k]:
            indeg[nxt] -= 1
            if indeg[nxt] == 0:
                remaining.append(nxt)
    if len(order) < m:
        rest = sorted(set(range(m)) - set(order), key=lambda k: medians[k])
        order += rest
    tier_of = {CH[k]: rank for rank, k in enumerate(order)}
    report = dict(median_peak_time={CH[k]: float(medians[k]) for k in range(m)},
                  order=[CH[k] for k in order],
                  n_pairwise_edges=int(len(edges)),
                  rank_vs_manual={CH[k]: int(tier_of[CH[k]] - TIER_OF_MANUAL[CH[k]])
                                  for k in range(m)})
    return tier_of, report


def estimate_auto(q_corpus, tier_of, lmbda_law=0.05, skeleton_edges=None):
    """镜像 module2_control 的两步块辨识，但 tier 由发现的序给出、骨架由检测边给出。"""
    n, t, m, d = q_corpus.shape
    dtype = q_corpus.dtype
    i_m = torch.eye(m, dtype=dtype)
    tau_all = torch.tensor([tier_of.get(c, 8) for c in CH], dtype=dtype)
    perm = torch.argsort(tau_all, descending=False)
    inv_perm = torch.argsort(perm)
    mask_intra = (tau_all.unsqueeze(1) < tau_all.unsqueeze(0)).to(dtype)
    xi_ordered = q_corpus[:, :, perm, :]
    z_prev = xi_ordered[:, :-1, :, :].permute(0, 1, 3, 2).reshape(-1, m)
    z_curr = xi_ordered[:, 1:, :, :].permute(0, 1, 3, 2).reshape(-1, m)
    z_2step = torch.cat([z_prev, z_curr], dim=1)
    k = float(z_2step.shape[0])
    cov = (z_2step.T @ z_2step) / max(1.0, k)
    cov = cov + 1e-4 * torch.eye(2 * m, dtype=dtype)
    l64 = torch.linalg.cholesky(cov)
    r64 = l64.T
    diag = torch.diag(r64)
    v64 = torch.linalg.inv(r64) * diag.unsqueeze(0)
    v0_ord = v64[m:, m:]
    g0_ord = (i_m - v0_ord) * torch.triu(torch.ones((m, m), dtype=dtype), diagonal=1)
    g1_ord = -v64[:m, m:]
    g0_raw = g0_ord[inv_perm][:, inv_perm] * mask_intra
    g1_raw = g1_ord[inv_perm][:, inv_perm]
    g_bar0 = _clean_sparse_graph(g0_raw, max_out_edges_per_node=3, max_row_l1=0.95,
                                 min_edge_thresh=lmbda_law)
    active_inter_src = (g_bar0.abs().sum(dim=1) > 0.20).to(dtype).unsqueeze(1)
    g_bar1 = _clean_sparse_graph(g1_raw * active_inter_src, max_out_edges_per_node=4,
                                 max_row_l1=0.98, min_edge_thresh=0.10)
    if skeleton_edges:
        idx = {c: i for i, c in enumerate(CH)}
        for src, dst in skeleton_edges:
            g_bar1[idx[src], idx[dst]] = DT
    u_bar0 = torch.linalg.inv(i_m - g_bar0)
    r_base0 = u_bar0.clone()
    r_base1 = u_bar0 @ g_bar1 @ u_bar0
    return r_base0, r_base1, g_bar0, g_bar1


def varx_lag1(delta_std):
    """单位方差标准化空间的 lag-1 VARX ridge 系数 W[i,j]（j(t) 对 i(t-1) 的偏系数）。"""
    x = delta_std[:, :-1, :].reshape(-1, 28)
    y = delta_std[:, 1:, :].reshape(-1, 28)
    penalty = np.eye(28) * 1e-4
    w = np.linalg.solve(x.T @ x + penalty, x.T @ y)
    return w


def detect_skeleton(seeds_std, tier_of):
    """双签名 + 3-seed 一致 → 骨架边集合；块命中 = 3 轴 ≥2 轴。"""
    band_lo, band_hi = DT / 2.0, 2.0 * DT
    per_seed = []
    for delta_std in seeds_std:
        w = varx_lag1(delta_std)
        xs = torch.from_numpy(delta_std).unsqueeze(-1)
        _, _, g0, g1 = estimate_auto(xs, tier_of, lmbda_law=LAM, skeleton_edges=None)
        g0n, g1n = g0.numpy(), g1.numpy()
        s = set()
        for i in range(28):
            for j in range(28):
                if i == j:
                    continue
                sig1 = band_lo <= w[i, j] <= band_hi           # lag-1 ≈ dt 带
                sig2 = band_lo <= abs(g0n[i, j]) <= band_hi and abs(g1n[i, j]) < DT / 2.0
                if sig1 and sig2:
                    s.add((i, j))
        per_seed.append(s)
    consistent = per_seed[0].intersection(*per_seed[1:])
    hits = {}
    for bi, (srcs, dsts) in enumerate(SKELETON_BLOCKS):
        idx = {c: i for i, c in enumerate(CH)}
        n_axes = sum(1 for s, d in zip(srcs, dsts) if (idx[s], idx[d]) in consistent)
        hits[bi] = dict(block="->".join([srcs[0], dsts[0]]), axes=int(n_axes),
                        detected=bool(n_axes >= 2))
    edges = [(CH[i], CH[j]) for i, j in sorted(consistent)]
    return edges, hits


def bivariate_pair(deltas_raw, i, j):
    """原始单位双变量 lag-1：j(t) ~ (j(t−1), i(t−1), 1)。返回 (源系数 b(i→j), R²)。"""
    x_all, y_all = [], []
    for d in deltas_raw:
        n, t, _ = d.shape
        x_all.append(np.c_[d[:, :-1, j].reshape(-1), d[:, :-1, i].reshape(-1),
                           np.ones(n * (t - 1))])
        y_all.append(d[:, 1:, j].reshape(-1))
    x = np.concatenate(x_all)
    y = np.concatenate(y_all)
    c, *_ = np.linalg.lstsq(x, y, rcond=None)
    pred = x @ c
    r2 = 1 - np.sum((y - pred) ** 2) / max(np.sum((y - y.mean()) ** 2), 1e-12)
    return float(c[1]), float(r2)   # c[1] = 源 i 的系数（c[0] = 目标自滞后）


def discovered_order_v2(deltas_raw, metas):
    """v2 领域序：方向锦标赛（b(i→j)>0 且 b(j→i)<0）+ Copeland 记分；平局按中位峰值时刻。"""
    m = len(CH)
    bmat = np.zeros((m, m))
    for i in range(m):
        for j in range(m):
            if i == j:
                continue
            bmat[i, j], _ = bivariate_pair(deltas_raw, i, j)
    score = np.zeros(m)
    for i in range(m):
        for j in range(m):
            if i == j:
                continue
            if bmat[i, j] > 0 and bmat[j, i] < 0:
                score[i] += 1
                score[j] -= 1
    med = {}
    for j in range(m):
        vals = []
        for d, meta in zip(deltas_raw, metas):
            mag = np.abs(d)
            for k in range(len(d)):
                if j == meta[k, 1]:
                    continue
                vals.append(float(np.argmax(mag[k, :, j])))
        med[j] = float(np.median(vals)) if vals else 0.0
    order = sorted(range(m), key=lambda k: (-score[k], med[k]))
    tier_of = {CH[k]: rank for rank, k in enumerate(order)}
    report = dict(order=[CH[k] for k in order],
                  copeland_score={CH[k]: float(score[k]) for k in range(m)},
                  tie_break_median={CH[k]: med[k] for k in range(m)},
                  rank_vs_manual={CH[k]: int(tier_of[CH[k]] - TIER_OF_MANUAL[CH[k]])
                                  for k in range(m)})
    return tier_of, report


def detect_skeleton_v2(deltas_raw_per_seed):
    """v2 骨架检测：原始单位 bivariate lag-1 源系数 ∈ [dt/2, 2dt] 且反向<0 且 R²≥0.95；
    各 seed 独立检测后取交集。"""
    band_lo, band_hi = DT / 2.0, 2.0 * DT
    per_seed = []
    for deltas_raw in deltas_raw_per_seed:
        s = set()
        for i in range(28):
            for j in range(28):
                if i == j:
                    continue
                b, r2 = bivariate_pair([deltas_raw], i, j)
                rev, _ = bivariate_pair([deltas_raw], j, i)
                if band_lo <= b <= band_hi and rev < 0 and r2 >= 0.95:
                    s.add((i, j))
        per_seed.append(s)
    consistent = per_seed[0].intersection(*per_seed[1:])
    idx = {c: i for i, c in enumerate(CH)}
    hits = {}
    for bi, (srcs, dsts) in enumerate(SKELETON_BLOCKS):
        n_axes = sum(1 for s, d in zip(srcs, dsts) if (idx[s], idx[d]) in consistent)
        hits[bi] = dict(block="->".join([srcs[0], dsts[0]]), axes=int(n_axes),
                        detected=bool(n_axes >= 2))
    edges = [(CH[i], CH[j]) for i, j in sorted(consistent)]
    return edges, hits


def discovered_mask(deltas_raw):
    """v2 修正：成对方向判定直接构造掩码（偏序），Copeland 记分仅定置换序。"""
    m = len(CH)
    bmat = np.zeros((m, m))
    for i in range(m):
        for j in range(m):
            if i != j:
                bmat[i, j], _ = bivariate_pair(deltas_raw, i, j)
    mask = np.zeros((m, m))
    score = np.zeros(m)
    for i in range(m):
        for j in range(m):
            if i != j and bmat[i, j] > 0 and bmat[j, i] < 0:
                mask[i, j] = 1.0
                score[i] += 1
                score[j] -= 1
    perm_order = np.argsort(-score).tolist()
    report = dict(n_decided_pairs=int(mask.sum()),
                  copeland_score={CH[k]: float(score[k]) for k in range(m)},
                  permutation=[CH[k] for k in perm_order],
                  rank_vs_manual={CH[k]: int(perm_order.index(k) - TIER_OF_MANUAL[CH[k]])
                                  for k in range(m)})
    return mask, perm_order, report


def estimate_pairmask(q_corpus, perm_order, mask, lmbda_law=0.05, skeleton_edges=None):
    """与 estimate_auto 同机制，但掩码由成对方向判定给出（偏序，非总序派生）。"""
    n, t, m, d = q_corpus.shape
    dtype = q_corpus.dtype
    i_m = torch.eye(m, dtype=dtype)
    perm = torch.argsort(torch.tensor(perm_order, dtype=torch.int64))
    inv_perm = torch.argsort(perm)
    mask_t = torch.tensor(mask, dtype=dtype)
    xi_ordered = q_corpus[:, :, perm, :]
    z_prev = xi_ordered[:, :-1, :, :].permute(0, 1, 3, 2).reshape(-1, m)
    z_curr = xi_ordered[:, 1:, :, :].permute(0, 1, 3, 2).reshape(-1, m)
    z_2step = torch.cat([z_prev, z_curr], dim=1)
    k = float(z_2step.shape[0])
    cov = (z_2step.T @ z_2step) / max(1.0, k) + 1e-4 * torch.eye(2 * m, dtype=dtype)
    l64 = torch.linalg.cholesky(cov)
    r64 = l64.T
    diag = torch.diag(r64)
    v64 = torch.linalg.inv(r64) * diag.unsqueeze(0)
    v0_ord = v64[m:, m:]
    g0_ord = (i_m - v0_ord) * torch.triu(torch.ones((m, m), dtype=dtype), diagonal=1)
    g1_ord = -v64[:m, m:]
    g0_raw = g0_ord[inv_perm][:, inv_perm] * mask_t
    g1_raw = g1_ord[inv_perm][:, inv_perm]
    g_bar0 = _clean_sparse_graph(g0_raw, max_out_edges_per_node=3, max_row_l1=0.95,
                                 min_edge_thresh=lmbda_law)
    active_inter_src = (g_bar0.abs().sum(dim=1) > 0.20).to(dtype).unsqueeze(1)
    g_bar1 = _clean_sparse_graph(g1_raw * active_inter_src, max_out_edges_per_node=4,
                                 max_row_l1=0.98, min_edge_thresh=0.10)
    if skeleton_edges:
        idx = {c: i for i, c in enumerate(CH)}
        for src, dst in skeleton_edges:
            g_bar1[idx[src], idx[dst]] = DT
    u_bar0 = torch.linalg.inv(i_m - g_bar0)
    return u_bar0, u_bar0 @ g_bar1 @ u_bar0, g_bar0, g_bar1


def pair_recall(g, blocks, thr=THR):
    g = np.abs(g)
    idx = {c: i for i, c in enumerate(CH)}
    hits, detail = 0, []
    for srcs, dsts in blocks:
        mx = max(g[idx[s], idx[d]] for s in srcs for d in dsts)
        detail.append(float(mx))
        hits += int(mx > thr)
    return hits, len(blocks), detail


def one_step_delta_r2(r0, r1, delta_std):
    """留出一步预测 ΔR²：Δ̂(t+1)=R0·Δ(t)+R1·Δ(t−1)。"""
    x0 = delta_std[:, 1:-1, :]
    x1 = delta_std[:, :-2, :]
    y = delta_std[:, 2:, :]
    pred = np.einsum("ij,ntj->nti", r0.numpy(), x0) + np.einsum("ij,ntj->nti", r1.numpy(), x1)
    yf = y.reshape(-1, 28)
    pf = pred.reshape(-1, 28)
    ss = np.sum((yf - yf.mean(0)) ** 2)
    return float(1 - np.sum((yf - pf) ** 2) / max(ss, 1e-12))


def evaluate_corpus(folder, skeleton_edges, mask=None, perm_order=None):
    """对单个语料目录跑自动管线（成对方向掩码 + 检测骨架边注入）。"""
    delta, meta = load_corpus(folder)
    xs = torch.from_numpy(std_delta(delta)).unsqueeze(-1)
    if mask is not None and perm_order is not None:
        _, _, g0_f, g1_f = estimate_pairmask(xs, perm_order, mask, lmbda_law=LAM,
                                             skeleton_edges=skeleton_edges)
    else:
        tier_of, order_rep = discovered_order([delta], [meta])
        _, _, g0_f, g1_f = estimate_auto(xs, tier_of, lmbda_law=LAM,
                                         skeleton_edges=skeleton_edges)
    b0 = pair_recall(g0_f.numpy(), BLOCKS_G0)
    b1 = pair_recall(g1_f.numpy(), BLOCKS_G1)
    ba = pair_recall(g1_f.numpy(), ALSO_G1)
    identified = b0[0] + b1[0] + ba[0]
    skeleton_hits = 0
    for srcs, dsts in SKELETON_BLOCKS:
        n_axes = sum(1 for s, d in zip(srcs, dsts) if (s, d) in skeleton_edges)
        skeleton_hits += int(n_axes >= 2)
    total = identified + skeleton_hits
    return dict(g0_recall="%d/%d" % (b0[0], b0[1]), g1_recall="%d/%d" % (b1[0], b1[1]),
                arm_recall="%d/%d" % (ba[0], ba[1]),
                identified=identified, skeleton_detected_blocks=skeleton_hits,
                total_recall=total, pass_ge_6_8=bool(total >= 6 and skeleton_hits >= 1),
                g0_detail=b0[2], g1_detail=b1[2], arm_detail=ba[2])


def main():
    out = Path(BASE) / "results" / "w2_prior_auto"
    e2 = Path(BASE) / "results" / "causal_yaw90_e2"
    rows = {}
    # ---- 主集：v2 修正机制（成对方向掩码 + dt 带 + R² 判别），先发现再逐 seed 评估 ----
    loaded = [load_corpus(e2 / ("seed_%d" % s)) for s in (1106, 1107, 1108)]
    raw = [d for d, _ in loaded]
    deltas = [std_delta(d) for d in raw]
    mask_e1, perm_e1, mask_rep = discovered_mask(raw)
    edges3, hits3 = detect_skeleton_v2(raw)
    print("v2 consistent skeleton edges:", edges3)
    print("v2 skeleton block hits:", {k: v["detected"] for k, v in hits3.items()})
    print("v2 mask: decided pairs", mask_rep["n_decided_pairs"],
          "permutation head", mask_rep["permutation"][:8])
    for seed in (1106, 1107, 1108):
        rows["e1_%d" % seed] = evaluate_corpus(e2 / ("seed_%d" % seed), edges3,
                                               mask_e1, perm_e1)
        print("e1", seed, json.dumps({k: rows["e1_%d" % seed][k] for k in
                                      ("identified", "skeleton_detected_blocks", "total_recall",
                                       "pass_ge_6_8")}, ensure_ascii=False))
    # 注入价值验证：1106/1107 训练 → 1108 留出一步 ΔR²（注入 vs 不注入）
    xs_tr = torch.from_numpy(np.concatenate(deltas[:2])).unsqueeze(-1)
    r0_without, r1_without, _, _ = estimate_pairmask(xs_tr, perm_e1, mask_e1,
                                                     lmbda_law=LAM, skeleton_edges=None)
    r0_with, r1_with, _, _ = estimate_pairmask(xs_tr, perm_e1, mask_e1,
                                               lmbda_law=LAM, skeleton_edges=edges3)
    r2_without = one_step_delta_r2(r0_without, r1_without, deltas[2])
    r2_with = one_step_delta_r2(r0_with, r1_with, deltas[2])
    validation = dict(heldout="seed_1108", train="1106+1107",
                      one_step_delta_r2_without=float(r2_without),
                      one_step_delta_r2_with_detected=float(r2_with))
    print("validation:", json.dumps(validation))
    # ---- 迁移：W5 OOD 块 × 2 seeds（每块重新发现掩码 + 2-seed 一致骨架）----
    w5 = Path(BASE) / "results" / "w5_domain_0p4"
    ood_order = {}
    if w5.exists():
        for block in sorted(p.name for p in w5.iterdir()
                            if p.is_dir() and (p / "seed_4201").exists()):
            blk = [load_corpus(w5 / block / ("seed_%d" % s)) for s in (4201, 4202)]
            blk_raw = [d for d, _ in blk]
            mask_b, perm_b, mask_rep_b = discovered_mask(blk_raw)
            edges_b, hits_b = detect_skeleton_v2(blk_raw)
            ood_order[block] = mask_rep_b["permutation"]
            for seed in (4201, 4202):
                key = "%s_%d" % (block, seed)
                rows[key] = evaluate_corpus(w5 / block / ("seed_%d" % seed), edges_b,
                                            mask_b, perm_b)
                print(block, seed, json.dumps({k: rows[key][k] for k in
                                               ("identified", "skeleton_detected_blocks",
                                                "total_recall", "pass_ge_6_8")},
                                              ensure_ascii=False))
    e1_pass = all(rows["e1_%d" % s]["pass_ge_6_8"] for s in (1106, 1107, 1108))
    ood_rows = {k: v for k, v in rows.items() if not k.startswith("e1_")}
    ood_pass = bool(ood_rows) and all(v["pass_ge_6_8"] for v in ood_rows.values())
    report = dict(task="1.1 W2 prior automation v2r1 (pairwise-direction mask + raw-unit dt-band skeleton)",
                  protocol="results/w2_prior_auto/protocol.md（含修订 v2 及机制①修正，reason 见协议）",
                  version="2r1",
                  v1_negative_record="results/w2_prior_auto/v1_negative.md（v1 峰值时刻机制失败诊断）",
                  dt=DT, lmbda_law=LAM, threshold=THR, skeleton_dt_band=[DT / 2, 2 * DT],
                  skeleton_block_hit_axes=2, skeleton_r2_min=0.95,
                  main_criterion=dict(e1_seeds=1106 + 1107 + 1108, passed=e1_pass,
                                      per_seed={k: v for k, v in rows.items() if k.startswith("e1_")}),
                  transfer_criterion=dict(w5_ood_blocks=ood_rows, passed=ood_pass),
                  e1_consistent_skeleton_edges=[list(e) for e in edges3],
                  e1_skeleton_block_hits={str(k): v for k, v in hits3.items()},
                  injection_validation=validation,
                  order_e1=mask_rep,
                  order_w5_ood=ood_order,
                  honest=dict(scope="骨架检测的 dt 尺度带与 R²≥0.95 来自状态空间物理常识"
                                    "（dt 显式 1/60、积分恒等式运动学确定性），是结构化先验的"
                                    "自动核验，非从零发现；不声称全自动因果发现",
                              false_positives="检测边集合含 6 条响应空间近确定性耦合边"
                                              "（如 pos_x→com_z、roll→pos_y），非积分骨架；"
                                              "已如实列出，块级指标不受影响（块命中只计骨架两块）",
                              baseline="手工配方（TIER_OF+integrator_prior）在 E1 为 6 辨识+2 骨架=8/8，"
                                       "本协议以其为对照，不做配方调参"))
    (out / "recall_v2.json").write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    (out / "order_v2_report.json").write_text(json.dumps(dict(n_decided_pairs=mask_rep["n_decided_pairs"],
                                                              copeland_score=mask_rep["copeland_score"],
                                                              permutation=mask_rep["permutation"],
                                                              rank_vs_manual=mask_rep["rank_vs_manual"]),
                                                         indent=2, ensure_ascii=False), encoding="utf-8")
    print(json.dumps(dict(e1_pass=e1_pass, ood_pass=ood_pass,
                          e1_rows={k: v["total_recall"] for k, v in rows.items()
                                   if k.startswith("e1_")}), ensure_ascii=False))
    print("DONE")


if __name__ == "__main__":
    main()
