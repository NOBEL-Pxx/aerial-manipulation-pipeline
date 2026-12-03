# -*- coding: utf-8 -*-
"""run_e1_longsteps.py -- 用 long_steps（60 步 = 1 s）补慢响应块（rate→attitude、vel→pos 等）"""
import os
import sys
import time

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


def pair_recall(G, blocks, thr=0.08):
    g = np.abs(G)
    idx = {c: i for i, c in enumerate(CH)}
    hits = 0
    for srcs, dsts in blocks:
        hits += int(any(g[idx[s], idx[d]] > thr for s in srcs for d in dsts))
    return hits, len(blocks)


def main():
    z = np.load(os.path.join(E2, "seed_1106", "long_steps.npz"))
    post = torch.from_numpy(z["post"].astype(np.float64))      # [600, 60, 28]
    fact = torch.from_numpy(z["factual"].astype(np.float64))   # 配对基线
    print("### long_steps post:", tuple(post.shape), "factual:", tuple(fact.shape))

    # 差分：干预响应 Δ = post − factual，消掉闭环共模（控制器）响应，露出开环物理链
    delta = post - fact
    print("### Δ=post−factual 幅值: mean=%.4e max=%.4e" % (delta.abs().mean(), delta.abs().max()))

    for label, raw in (("post", post), ("Δ=post−factual", delta)):
        mu = raw.mean(dim=(0, 1), keepdim=True)
        sd = raw.std(dim=(0, 1), keepdim=True).clamp(min=1e-9)
        xs = ((raw - mu) / sd).unsqueeze(-1)                  # [600, 60, 28, 1]
        for lam in (0.10, 0.05):
            t0 = time.time()
            R0, R1, G0, G1 = estimate_corpus_base_matrices_control(
                xs, channel_names=CH, lmbda_law=lam)
            g0, g1 = G0.numpy(), G1.numpy()
            nz0, nz1 = int((np.abs(g0) > 0.08).sum()), int((np.abs(g1) > 0.08).sum())
            b0 = pair_recall(g0, BLOCKS_G0)
            b1 = pair_recall(g1, BLOCKS_G1)
            ba = pair_recall(g1, ALSO_G1)
            print("### [%s lmbda=%.2f %.1fs] G0边=%d G1边=%d | 同帧 %d/%d 链 %d/%d 臂链 %d/%d 总 %d/%d"
                  % (label, lam, time.time() - t0, nz0, nz1,
                     b0[0], b0[1], b1[0], b1[1], ba[0], ba[1],
                     b0[0] + b1[0] + ba[0], b0[1] + b1[1] + ba[1]))
            # 逐块明细（定位缺块）
            idx = {c: i for i, c in enumerate(CH)}
            detail = []
            for srcs, dsts in BLOCKS_G1:
                mx = max(abs(g1[idx[s], idx[d]]) for s in srcs for d in dsts)
                detail.append("%s→%s=%.2f" % (srcs[0].split("_")[0], dsts[0].split("_")[0], mx))
            print("### [%s lmbda=%.2f] 链块峰值: %s" % (label, lam, " | ".join(detail)))

    # 积分先验版本：Δ 差分 + 先验注入
    for lam in (0.10, 0.05):
        R0, R1, G0, G1 = estimate_corpus_base_matrices_control(
            ((delta - delta.mean(dim=(0, 1), keepdim=True))
             / delta.std(dim=(0, 1), keepdim=True).clamp(min=1e-9)).unsqueeze(-1),
            channel_names=CH, lmbda_law=lam, integrator_prior=True)
        g0, g1 = G0.numpy(), G1.numpy()
        nz0, nz1 = int((np.abs(g0) > 0.08).sum()), int((np.abs(g1) > 0.08).sum())
        b0 = pair_recall(g0, BLOCKS_G0)
        b1 = pair_recall(g1, BLOCKS_G1)
        ba = pair_recall(g1, ALSO_G1)
        print("### [Δ+积分先验 lmbda=%.2f] G0边=%d G1边=%d | 同帧 %d/%d 链 %d/%d 臂链 %d/%d 总 %d/%d"
              % (lam, nz0, nz1, b0[0], b0[1], b1[0], b1[1], ba[0], ba[1],
                 b0[0] + b1[0] + ba[0], b0[1] + b1[1] + ba[1]))
        I = torch.eye(28, dtype=torch.float64)
        err = float((torch.linalg.inv(I - G0) @ (I - G0) - I).abs().max())
        print("### [Δ+积分先验 lmbda=%.2f] 算子自洽 U0@V0-I = %.2e" % (lam, err))

    # 以 Δ 差分 + lmbda=0.05 输出最强边
    mu = delta.mean(dim=(0, 1), keepdim=True)
    sd = delta.std(dim=(0, 1), keepdim=True).clamp(min=1e-9)
    xs = ((delta - mu) / sd).unsqueeze(-1)
    R0, R1, G0, G1 = estimate_corpus_base_matrices_control(xs, channel_names=CH, lmbda_law=0.05)
    g1 = G1.numpy()
    absg = np.abs(g1)
    mask = ~np.eye(28, dtype=bool)
    idx = np.argsort(absg[mask])[::-1][:12]
    rr, cc = np.where(mask)
    print("### [long60] G1 最强边: " + ", ".join(
        "%s→%s=%.2f" % (CH[rr[i]], CH[cc[i]], g1[rr[i], cc[i]]) for i in idx))
    absg0 = np.abs(G0.numpy())
    idx0 = np.argsort(absg0[mask])[::-1][:6]
    print("### [long60] G0 最强边: " + ", ".join(
        "%s→%s=%.2f" % (CH[rr[i]], CH[cc[i]], G0.numpy()[rr[i], cc[i]]) for i in idx0))

    os.makedirs(os.path.join(E2, "e1_longsteps"), exist_ok=True)
    np.savez(os.path.join(E2, "e1_longsteps", "long_result.npz"),
             g0=G0.numpy(), g1=G1.numpy(), r0=R0.numpy(), r1=R1.numpy(),
             mu=mu.squeeze().numpy(), sd=sd.squeeze().numpy())
    print("### 已存 e1_longsteps/long_result.npz")
    print("### DONE")


if __name__ == "__main__":
    main()
