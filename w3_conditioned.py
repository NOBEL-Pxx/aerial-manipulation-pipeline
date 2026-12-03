# -*- coding: utf-8 -*-
"""w3_conditioned.py -- W3 上下文条件化因果算子（离线原型）

动机（与健康监控 V3 同源）：池化算子在 40 个臂位形上平均 → 跨配置偏差。
本实验三问：
  E1 证据：逐配置辨识的 (G0,G1) 关键物理边是否随配置上下文（5 臂目标+高度）系统变化？
  E2 模型：边权做上下文线性回归（edge_ij = β_ij·context，7 维），用训练配置拟合；
  E3 收益：留出配置（40-49）上，上下文预测图 vs 池化图的块召回对比（预注册目标 ≥6/8）。

数据：causal_yaw90_e2/seed_1106 long_steps（600 窗 60 步，12 窗/配置，配对 Δ）。
"""
import os
import sys
import json
import numpy as np
import torch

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
BLOCKS_G0 = [(("torque_x", "torque_y", "torque_z"), ("rate_x", "rate_y", "rate_z")),
             (("rotor_0", "rotor_1", "rotor_2", "rotor_3"), ("rate_x", "rate_y", "rate_z"))]
BLOCKS_G1 = [(("torque_x", "torque_y", "torque_z"), ("rate_x", "rate_y", "rate_z")),
             (("rate_x", "rate_y", "rate_z"), ("roll", "pitch", "yaw")),
             (("roll", "pitch", "yaw"), ("vel_x", "vel_y", "vel_z")),
             (("vel_x", "vel_y", "vel_z"), ("pos_x", "pos_y", "pos_z"))]
ALSO_G1 = [(("joint_pan", "joint_lift", "joint_elbow", "joint_wrist_flex",
             "joint_wrist_roll", "joint_gripper"), ("torque_x", "torque_y", "torque_z")),
           (("com_x", "com_y", "com_z"), ("torque_x", "torque_y", "torque_z"))]


def pair_recall(g, blocks, thr=0.08):
    idx = {c: i for i, c in enumerate(CH)}
    hits = 0
    for srcs, dsts in blocks:
        hits += int(any(abs(g[idx[s], idx[d]]) > thr for s in srcs for d in dsts))
    return hits, len(blocks)


def main():
    z = np.load(os.path.join(E2, "seed_1106", "long_steps.npz"))
    schema = json.load(open(os.path.join(E2, "seed_1106", "schema.json"), encoding="utf-8"))
    post = torch.from_numpy(z["post"].astype(np.float64))
    fact = torch.from_numpy(z["factual"].astype(np.float64))
    meta = z["metadata"]                                   # [600,3] config,joint,sign
    delta = post - fact
    contexts = np.array([[1., *c["target"][:5], c["height"]] for c in schema["conditions"]])

    mu = delta.mean(dim=(0, 1), keepdim=True)
    sd = delta.std(dim=(0, 1), keepdim=True).clamp(min=1e-9)
    dstd = (delta - mu) / sd

    # ---- 逐配置辨识 ----
    graphs = {}   # config -> (G0, G1)
    for cfg in range(50):
        sel = meta[:, 0] == cfg
        R0, R1, G0, G1 = estimate_corpus_base_matrices_control(
            dstd[sel].unsqueeze(-1), channel_names=CH, lmbda_law=0.05, integrator_prior=True)
        graphs[cfg] = (G0.numpy(), G1.numpy())

    # ---- E1: 关键物理边的跨配置变异 ----
    keys = [(0, 21, "joint_pan->torque_x"), (19, 21, "com_y->torque_x"), (21, 15, "torque_x->rate_x"),
            (24, 16, "rotor_0->rate_y"), (13, 9, "pitch->vel_x")]
    print("### E1 关键边跨配置变异（40 训练配置）")
    for i, j, name in keys:
        g1 = np.array([graphs[c][1][i, j] for c in range(40)])
        print("  %-20s mean=%.3f std=%.3f min=%.3f max=%.3f" % (name, g1.mean(), g1.std(), g1.min(), g1.max()))

    # ---- E2: 上下文线性边权模型 ----
    train = list(range(40))
    test = list(range(40, 50))
    M = 28
    B = {}
    for i in range(M):
        for j in range(M):
            vals0 = np.array([graphs[c][0][i, j] for c in train])
            vals1 = np.array([graphs[c][1][i, j] for c in train])
            B[(0, i, j)] = np.linalg.lstsq(contexts[train], vals0, rcond=None)[0]
            B[(1, i, j)] = np.linalg.lstsq(contexts[train], vals1, rcond=None)[0]

    def predict(cfg):
        g0 = np.zeros((M, M))
        g1 = np.zeros((M, M))
        for i in range(M):
            for j in range(M):
                g0[i, j] = contexts[cfg] @ B[(0, i, j)]
                g1[i, j] = contexts[cfg] @ B[(1, i, j)]
        return g0, g1

    # ---- E3: 留出配置块召回：池化 vs 上下文预测 ----
    pooled_train_sel = np.isin(meta[:, 0], train)
    R0, R1, G0p, G1p = estimate_corpus_base_matrices_control(
        dstd[pooled_train_sel].unsqueeze(-1), channel_names=CH, lmbda_law=0.05, integrator_prior=True)
    G0p, G1p = G0p.numpy(), G1p.numpy()

    def block_scores(g0, g1):
        b0 = pair_recall(g0, BLOCKS_G0)
        b1 = pair_recall(g1, BLOCKS_G1)
        ba = pair_recall(g1, ALSO_G1)
        return b0[0] + b1[0] + ba[0], b0[1] + b1[1] + ba[1]

    print("### E3 留出配置块召回（10 配置平均）")
    pooled_scores = [block_scores(G0p, G1p)[0] for _ in test]
    cond_scores = [block_scores(*predict(c))[0] for c in test]
    print("  池化图:      mean=%.2f/8  per-config=%s" % (np.mean(pooled_scores), pooled_scores))
    print("  上下文预测图: mean=%.2f/8  per-config=%s" % (np.mean(cond_scores), cond_scores))

    # 边权相关：预测 vs 真逐配置
    err_pool = 0.0
    err_cond = 0.0
    tot = 0.0
    for c in test:
        g0t, g1t = graphs[c]
        g0c, g1c = predict(c)
        err_pool += np.sum((G0p - g0t) ** 2) + np.sum((G1p - g1t) ** 2)
        err_cond += np.sum((g0c - g0t) ** 2) + np.sum((g1c - g1t) ** 2)
        tot += np.sum(g0t ** 2) + np.sum(g1t ** 2)
    print("### 边权均方误差（留出配置，归一化）：池化=%.3f  上下文=%.3f" % (err_pool / tot, err_cond / tot))
    print("### DONE")


if __name__ == "__main__":
    main()
