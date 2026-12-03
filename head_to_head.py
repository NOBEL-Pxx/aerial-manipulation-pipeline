# -*- coding: utf-8 -*-
"""head_to_head.py -- 闭式因果变体 vs Codex FIR 参考算子（同一协议、同一测试窗）

协议对齐（对照 analyze_causal_yaw90_e2.py）：
  - 训练 = long_steps 中 config<40 的窗；测试 = config>=40（Codex 的留出划分）
  - 预测量 = 干预响应 Δ = post − factual，评价通道 = [pos 6-8, att 12-14, rate 15-17]
  - 指标 = 同一 score()：delta_R2 / MAE / max_error（短窗 8 步 + 全 60 步）
我方模型：控制域变体算子 (G0,G1)（module2_control，积分先验），线性响应模拟：
  x(t+1) = A·(x(t) + e_j·du(t))，A = -inv(V0)·V1；du 为实际施加的关节命令增量（标准化）
诚实边界：我方是单算子池化（无上下文条件化），Codex 是 7 维上下文条件 FIR——差异本身就是结论。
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
EVAL = [6, 7, 8, 12, 13, 14, 15, 16, 17]          # Codex 的 CHANNELS


def score(pred, truth):
    residual = pred - truth
    denom = np.sum((truth - truth.mean(axis=(0, 1), keepdims=True)) ** 2)
    return dict(delta_R2=float(1 - np.sum(residual ** 2) / denom) if denom > 1e-20 else None,
                MAE=float(abs(residual).mean()), max_error=float(abs(residual).max()))


def main():
    z = np.load(os.path.join(E2, "seed_1106", "long_steps.npz"))
    post = torch.from_numpy(z["post"].astype(np.float64))
    fact = torch.from_numpy(z["factual"].astype(np.float64))
    applied = torch.from_numpy(z["applied_target"].astype(np.float64))          # [600,60,6]
    fact_applied = torch.from_numpy(z["factual_applied_target"].astype(np.float64))
    meta = z["metadata"]                                                         # [600,3] config,joint,sign

    tr_mask = meta[:, 0] < 40
    te_mask = meta[:, 0] >= 40
    delta = post - fact
    mu = delta[tr_mask].mean(dim=(0, 1), keepdim=True)
    sd = delta[tr_mask].std(dim=(0, 1), keepdim=True).clamp(min=1e-9)

    # 1) 用训练窗辨识我方算子
    tr = ((delta[tr_mask] - mu) / sd).unsqueeze(-1)
    R0, R1, G0, G1 = estimate_corpus_base_matrices_control(
        tr, channel_names=CH, lmbda_law=0.05, integrator_prior=True)
    M = G0.shape[0]
    V0 = torch.eye(M, dtype=torch.float64) - G0
    V1 = -G1
    U0 = torch.linalg.inv(V0)
    A_r = -V1 @ U0                                  # 行侧一步传播：q_k = E_k U0 + q_{k-1} A_r

    # 2) 测试窗：脉冲响应卷积（行语义：对节点 j 的单位创新，响应 = U0[j,:]·A_r^l）
    H = post.shape[1]
    step_pred, step_true = [], []
    for i in np.flatnonzero(te_mask):
        joint = int(meta[i, 1])
        dose_raw = applied[i] - fact_applied[i]                             # [60,6]
        du = np.diff(np.concatenate([np.zeros((1, 6)), dose_raw.numpy()], axis=0), axis=0)
        # 脉冲响应（标准化空间，行向量）
        imp = torch.zeros((H, M), dtype=torch.float64)
        row = U0[joint, :].clone()
        for l in range(H):
            imp[l] = row
            row = row @ A_r
        pred = np.zeros((H, M))
        for k in range(H):
            if abs(du[k, joint]) > 1e-12:
                pred[k:] += (imp[:H - k] * (du[k, joint] / sd[0, 0, joint].item())).numpy()
        step_pred.append(pred * sd[0, 0].numpy())                           # 反标准化
        step_true.append(delta[i].numpy())
    step_pred = np.stack(step_pred)
    step_true = np.stack(step_true)

    mine = {}
    for name, idx in [("position_m", slice(0, 3)), ("attitude_rad", slice(3, 6)),
                      ("body_rate_rad_s", slice(6, 9))]:
        mine["short_" + name] = score(step_pred[:, :8, EVAL][:, :, idx], step_true[:, :8, EVAL][:, :, idx])
        mine["long_step_" + name] = score(step_pred[:, :, EVAL][:, :, idx], step_true[:, :, EVAL][:, :, idx])

    codex = json.load(open(os.path.join(E2, "analysis_1106", "report.json"), encoding="utf-8"))["metrics"]

    print("%-26s %12s %12s" % ("指标", "我方(闭式因果)", "Codex(FIR)"))
    for k in ("short_position_m", "long_step_position_m", "short_attitude_rad",
              "long_step_attitude_rad", "short_body_rate_rad_s", "long_step_body_rate_rad_s"):
        print("%-26s %11.5fΔR² %11.5fΔR²" % (k, mine[k]["delta_R2"], codex[k]["delta_R2"]))
        print("%-26s MAE %.3e | max %.3e   MAE %.3e | max %.3e" % (
            "", mine[k]["MAE"], mine[k]["max_error"], codex[k]["MAE"], codex[k]["max_error"]))

    os.makedirs(os.path.join(E2, "e1_head2head"), exist_ok=True)
    np.savez(os.path.join(E2, "e1_head2head", "h2h.npz"),
             step_prediction=step_pred, step_truth=step_true)
    json.dump({"mine": mine, "codex": codex},
              open(os.path.join(E2, "e1_head2head", "h2h.json"), "w", encoding="utf-8"),
              indent=2)
    print("### 已存 e1_head2head/h2h.{npz,json}")
    print("### DONE")


if __name__ == "__main__":
    main()
