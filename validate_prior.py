# -*- coding: utf-8 -*-
"""validate_prior.py -- 一步预测验证：积分先验是否真改善预测（闭式 vs 数据）"""
import os
import sys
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


def one_step_r2(G0, G1, xs_test):
    """块双对角模型的一步预测：V0 x(t+1) + V1 x(t) = 0 -> x(t+1) = -inv(V0) V1 x(t)
    标准化空间下与 Δ 数据比较（逐通道平均 R²）。"""
    M = G0.shape[0]
    V0 = torch.eye(M, dtype=torch.float64) - G0
    V1 = -G1
    A = -torch.linalg.inv(V0) @ V1                      # [M, M] 一步转移
    r2s = []
    for n in range(min(xs_test.shape[0], 200)):
        x = xs_test[n]                                   # [T, M, 1]
        for t in range(x.shape[0] - 1):
            pred = A @ x[t]
            true = x[t + 1]
            ss = ((true - pred) ** 2).sum() / ((true - true.mean()) ** 2).sum()
            r2s.append(1.0 - float(ss))
    return float(np.mean(r2s))


def main():
    z = np.load(os.path.join(E2, "seed_1106", "long_steps.npz"))
    post = torch.from_numpy(z["post"].astype(np.float64))
    fact = torch.from_numpy(z["factual"].astype(np.float64))
    delta = post - fact
    mu = delta[:480].mean(dim=(0, 1), keepdim=True)
    sd = delta[:480].std(dim=(0, 1), keepdim=True).clamp(min=1e-9)
    tr = ((delta[:480] - mu) / sd).unsqueeze(-1)         # 训练
    te = ((delta[480:] - mu) / sd).unsqueeze(-1)         # 留出测试

    for prior in (False, True):
        R0, R1, G0, G1 = estimate_corpus_base_matrices_control(
            tr, channel_names=CH, lmbda_law=0.05, integrator_prior=prior)
        r2 = one_step_r2(G0, G1, te)
        print("### integrator_prior=%-5s 留出一步预测平均 R² = %.5f" % (str(prior), r2))

    # 对照：纯惯性（A=I，x(t+1)=x(t)）
    r2_inert = []
    for n in range(min(te.shape[0], 200)):
        for t in range(te.shape[1] - 1):
            true = te[n, t + 1]
            ss = ((true - te[n, t]) ** 2).sum() / ((true - true.mean()) ** 2).sum()
            r2_inert.append(1.0 - float(ss))
    print("### 对照(纯惯性 x(t+1)=x(t)) 平均 R² = %.5f" % float(np.mean(r2_inert)))
    print("### DONE")


if __name__ == "__main__":
    main()
