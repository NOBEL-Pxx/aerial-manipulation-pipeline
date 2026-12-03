# -*- coding: utf-8 -*-
"""run_e1_control.py -- C 号适配评估：控制域变体 vs 上游（同语料、同指标）"""
import os
import sys
import hashlib
import time

import numpy as np
import torch

BASE = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划"
E2 = os.path.join(BASE, "results", "causal_yaw90_e2")
CORE = r"C:\Users\Administrator\Downloads\CausalPhi_CVPR\core"
sys.path.insert(0, BASE)
sys.path.insert(0, CORE)

from module2_control import estimate_corpus_base_matrices_control   # noqa: E402

CH = ["joint_pan", "joint_lift", "joint_elbow", "joint_wrist_flex", "joint_wrist_roll",
      "joint_gripper", "pos_x", "pos_y", "pos_z", "vel_x", "vel_y", "vel_z",
      "roll", "pitch", "yaw", "rate_x", "rate_y", "rate_z",
      "com_x", "com_y", "com_z", "torque_x", "torque_y", "torque_z",
      "rotor_0", "rotor_1", "rotor_2", "rotor_3"]

# 物理预期边（时间前向链，应落在 G1）
EXPECTED_G1 = set()
for j in (21, 22, 23):
    for r in (15, 16, 17):
        EXPECTED_G1.add((j, r))          # 力矩 -> 角速度
for r in (15, 16, 17):
    for a in (12, 13, 14):
        EXPECTED_G1.add((r, a))          # 角速度 -> 姿态
for a in (12, 13, 14):
    for v in (9, 10, 11):
        EXPECTED_G1.add((a, v))          # 姿态 -> 速度
for v in (9, 10, 11):
    for p in (6, 7, 8):
        EXPECTED_G1.add((v, p))          # 速度 -> 位置

# 物理预期边（瞬时，应落在 G0）
EXPECTED_G0 = set()
for j in (21, 22, 23):
    for r in (15, 16, 17):
        EXPECTED_G0.add((j, r))          # 力矩 -> 角速度
for rot in (24, 25, 26, 27):
    for r in (15, 16, 17):
        EXPECTED_G0.add((rot, r))        # 桨 -> 角速度


def report(G0, G1, label):
    g0, g1 = G0.detach().cpu().numpy(), G1.detach().cpu().numpy()
    thr = 0.08
    nz0, nz1 = int((np.abs(g0) > thr).sum()), int((np.abs(g1) > thr).sum())
    r0 = sum(1 for (s, t) in EXPECTED_G0 if abs(g0[s, t]) > thr)
    r1 = sum(1 for (s, t) in EXPECTED_G1 if abs(g1[s, t]) > thr)
    print("### [%s] G0边=%d G1边=%d | 同帧物理召回 %d/%d | 跨步物理召回 %d/%d"
          % (label, nz0, nz1, r0, len(EXPECTED_G0), r1, len(EXPECTED_G1)))
    absg1 = np.abs(g1)
    mask = ~np.eye(28, dtype=bool)
    idx = np.argsort(absg1[mask])[::-1][:10]
    rr, cc = np.where(mask)
    print("### [%s] G1 最强边: %s" % (label, ", ".join(
        "%s→%s=%.2f" % (CH[rr[i]], CH[cc[i]], g1[rr[i], cc[i]]) for i in idx)))


def main():
    q = torch.load(os.path.join(E2, "seed_1106", "q_corpus.pt"), map_location="cpu").to(torch.float64)
    train = q[:2000]
    mu = train.mean(dim=(0, 1, 3), keepdim=True)
    sd = train.std(dim=(0, 1, 3), keepdim=True).clamp(min=1e-9)
    train_s = (train - mu) / sd
    print("### 语料 [2000,8,28,1]（标准化后）")

    for lam in (0.10, 0.05, 0.02):
        t0 = time.time()
        R0, R1, G0, G1 = estimate_corpus_base_matrices_control(
            train_s, channel_names=CH, lmbda_law=lam)
        report(G0, G1, "control lmbda=%.2f (%.1fs)" % (lam, time.time() - t0))

    # 算子自洽
    I = np.eye(28)
    V0 = I - G0.numpy()
    err = np.abs(np.linalg.inv(V0) @ V0 - I).max()
    print("### 算子自洽 U0@V0-I = %.3e" % err)

    os.makedirs(os.path.join(E2, "e1_control"), exist_ok=True)
    np.savez(os.path.join(E2, "e1_control", "control_result.npz"),
             g0=G0.numpy(), g1=G1.numpy(), r0=R0.numpy(), r1=R1.numpy(),
             mu=mu.squeeze().numpy(), sd=sd.squeeze().numpy())
    print("### 已存 e1_control/control_result.npz")
    print("### DONE")


if __name__ == "__main__":
    main()
