# -*- coding: utf-8 -*-
"""run_e1_upstream.py -- E1-proper：上游 CausalPhi module2 直接跑在 Codex 语料上

目标（Codex 交接里显式留白的那块）：
  上游 module2 是"闭式因果反演"（估库级基底 G_bar0/G_bar1 + 逐轨迹 ADMM 反演）；
  Codex 的 reference_operators 是"条件 FIR 总响应"（自认不是机制图，不声称 CausalPhi 更强）。
  本脚本把未改动的上游 module2 直接喂 Codex 采的语料（seed_1106），三方对照：
    A. 上游恢复的 G_bar0/G_bar1 结构 vs 物理已知链（预期边）
    B. 上游 8 步预测（U 重传播）vs Codex 的 133ms delta_R2
    C. 上游反演的稀疏性/无环性（DAG 条件）

诚实声明：上游为 d=6 视频槽位设计，本语料是 d=1 控制通道；差异本身也是发现。
"""
import os
import sys
import json
import hashlib
import time

import numpy as np
import torch

BASE = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划"
E2 = os.path.join(BASE, "results", "causal_yaw90_e2")
CORE = r"C:\Users\Administrator\Downloads\CausalPhi_CVPR\core"
sys.path.insert(0, CORE)

from module2_chrono_inspre import (   # noqa: E402  上游未改动
    estimate_corpus_base_matrices,
    solve_bilevel_chrono_inspre,
    extract_clean_innovations,
)

MODULE2_SHA = hashlib.sha256(
    open(os.path.join(CORE, "module2_chrono_inspre.py"), "rb").read()).hexdigest()

# 通道表（seed_1106/schema.json）
CH = ["joint_pan", "joint_lift", "joint_elbow", "joint_wrist_flex", "joint_wrist_roll",
      "joint_gripper", "pos_x", "pos_y", "pos_z", "vel_x", "vel_y", "vel_z",
      "roll", "pitch", "yaw", "rate_x", "rate_y", "rate_z",
      "com_x", "com_y", "com_z", "torque_x", "torque_y", "torque_z",
      "rotor_0", "rotor_1", "rotor_2", "rotor_3"]
M = len(CH)

# 物理已知链（时间前向预期边，基于动力学：命令/力矩 -> 角速度 -> 姿态 -> 速度 -> 位置）
# 期望跨步边 (src -> dst) 的 (行=源, 列=目标) 集合
def expected_edges():
    E = set()
    for j in (21, 22, 23):            # 力矩 -> 角速度
        for r in (15, 16, 17):
            E.add((j, r))
    for r in (15, 16, 17):            # 角速度 -> 姿态
        for a in (12, 13, 14):
            E.add((r, a))
    for a in (12, 13, 14):            # 姿态 -> 速度
        for v in (9, 10, 11):
            E.add((a, v))
    for v in (9, 10, 11):             # 速度 -> 位置
        for p in (6, 7, 8):
            E.add((v, p))
    return E


def load_corpus():
    q = torch.load(os.path.join(E2, "seed_1106", "q_corpus.pt"), map_location="cpu")
    q = q.to(torch.float64)
    print("### 语料 q_corpus:", tuple(q.shape), "dtype", q.dtype)
    train = q[:2000]
    test = q[2000:]
    return train, test


def analyze_graph(G, name):
    G = G.detach().cpu().numpy()
    Mx = G.shape[0]
    thr = 0.08
    nz = np.sum(np.abs(G) > thr)
    deg_out = (np.abs(G) > thr).sum(axis=1)
    exp = expected_edges()
    rec = sum(1 for (s, t) in exp if abs(G[s, t]) > thr)
    prec = rec / max(nz, 1)
    print("### [%s] 形状=%s  非零边(>%.2f)=%d  出度最大=%d" % (name, G.shape, thr, nz, int(deg_out.max()) if deg_out.size else 0))
    print("### [%s] 物理链边召回 = %d/%d = %.3f   精度 = %.3f" % (name, rec, len(exp), rec / len(exp), prec))
    # 打印最强边（跨类）
    absG = np.abs(G)
    mask = ~np.eye(Mx, dtype=bool)
    idx = np.argsort(absG[mask])[::-1][:12]
    rr, cc = np.where(mask)
    print("### [%s] 最强边: %s" % (name, ", ".join(
        "%s→%s=%.2f" % (CH[rr[i]], CH[cc[i]], G[rr[i], cc[i]]) for i in idx)))


def main():
    print("### module2 sha256 =", MODULE2_SHA)
    train, test = load_corpus()
    t0 = time.time()

    # ---- 控制域适配 1：逐通道 z-score 标准化（量纲混杂是 d=1 控制数据 vs d=6 视频槽位的核心差异）----
    mu = train.mean(dim=(0, 1, 3), keepdim=True)
    sd = train.std(dim=(0, 1, 3), keepdim=True).clamp(min=1e-9)
    train_s = (train - mu) / sd
    print("### 标准化后通道 std = 1（%.4f~%.4f）" % (train_s.std(dim=(0, 1, 3)).min(), train_s.std(dim=(0, 1, 3)).max()))

    # ---- 原始 vs 标准化 vs 预累加(绕过上游时间差分) × 稀疏度扫描 ----
    train_cs = torch.cumsum(train_s, dim=1)   # 内部 diff(cumsum(q))[t>=1] = q[t]，等效关闭时间差分
    for label, data in (("raw", train), ("std", train_s), ("std+cumsum", train_cs)):
        for lam in (0.10, 0.05, 0.02):
            t1 = time.time()
            R0, R1, G0, G1 = estimate_corpus_base_matrices(data, lmbda_law=lam)
            exp = expected_edges()
            nz0 = int((np.abs(G0.numpy()) > 0.08).sum())
            nz1 = int((np.abs(G1.numpy()) > 0.08).sum())
            rec0 = sum(1 for (s, t) in exp if abs(G0[s, t].item()) > 0.08)
            rec1 = sum(1 for (s, t) in exp if abs(G1[s, t].item()) > 0.08)
            print("### [%s lmbda=%.2f] 用时%.1fs G0边=%d G1边=%d 物理链召回 %d/%d + %d/%d"
                  % (label, lam, time.time() - t1, nz0, nz1, rec0, len(exp), rec1, len(exp)))

    # 以标准化 + lmbda=0.05 为准出结构分析
    R0, R1, G0, G1 = estimate_corpus_base_matrices(train_s, lmbda_law=0.05)
    analyze_graph(G0, "G_bar0(std,0.05)")
    analyze_graph(G1, "G_bar1(std,0.05)")

    I = np.eye(M)
    V0 = I - G0.numpy()
    U0 = np.linalg.inv(V0)
    err0 = np.abs(U0 @ V0 - I).max()
    print("### 算子自洽 U0@V0-I 最大误差 = %.3e" % err0)

    # 单轨迹反演 + 自重构
    q1 = (test[0:1] - mu) / sd
    t1 = time.time()
    Gt, Vt, Ut = solve_bilevel_chrono_inspre(
        q1, R0, R1, lmbda=0.06, rho=2.5, n_admm_iters=15,
        use_common_mode_proj=False, step_adaptive_tau=True,
        bilevel_pooling=True, exact_diag_constraint=True)
    print("### solve_bilevel 用时 %.2f s" % (time.time() - t1))
    D = 8 * M
    qf = q1.reshape(1, D, 1)
    E = torch.einsum("bid,ij->bjd", qf, Vt)
    Qh = torch.einsum("bid,ij->bjd", E, Ut)
    r2 = 1.0 - float(((Qh - qf) ** 2).sum() / ((qf - qf.mean()) ** 2).sum())
    print("### 自重构 R² = %.6f" % r2)

    out = dict(module2_sha256=MODULE2_SHA, g0=G0.numpy(), g1=G1.numpy(),
               r0=R0.numpy(), r1=R1.numpy(), mu=mu.squeeze().numpy(), sd=sd.squeeze().numpy(),
               self_recon_r2=float(r2))
    os.makedirs(os.path.join(E2, "e1_upstream"), exist_ok=True)
    np.savez(os.path.join(E2, "e1_upstream", "upstream_std_result.npz"), **out)
    print("### 已存 e1_upstream/upstream_std_result.npz")
    print("### DONE")


if __name__ == "__main__":
    main()
