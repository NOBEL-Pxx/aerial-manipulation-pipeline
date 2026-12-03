# -*- coding: utf-8 -*-
"""e3_detect.py -- E3：因果算子的不稳定性检测（真实语料分组，无需新采）

检测器机制（对应交接里 E3 规格）：
  1) 参考算子：低应力窗（max rotor < 7.0 N）辨识 (V0,V1)；
  2) 逐窗归一化线性残差 r = ||V0 x_t + V1 x_{t-1}|| / ||x||：
     饱和（高应力）窗的控制器非线性违反线性因果模型 → 残差应显著更大；
  3) 分组重辨识 A_r 谱半径 ρ：饱和组应更接近 1（极限环 = 临界稳定）；
  4) G0 转子块耦合幅度：k 缩放使转子间耦合在饱和组膨胀。
分组：low = max rotor < 7.0 N；high = max rotor > 8.0 N。
"""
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
M = len(CH)


def main():
    z = np.load(os.path.join(E2, "seed_1106", "long_steps.npz"))
    post = torch.from_numpy(z["post"].astype(np.float64))
    fact = torch.from_numpy(z["factual"].astype(np.float64))
    meta = z["metadata"]
    delta = post - fact
    tr = meta[:, 0] < 40
    mu = delta[tr].mean(dim=(0, 1), keepdim=True)
    sd = delta[tr].std(dim=(0, 1), keepdim=True).clamp(min=1e-9)
    x = (delta - mu) / sd                                    # [600,60,28]

    maxrot = post[:, :, 24:28].max(dim=2).values.max(dim=1).values.numpy()
    low = maxrot < 7.0
    high = maxrot > 8.0
    print("### 分组：low(max rotor<7.0)=%d 窗，high(>8.0)=%d 窗" % (int(low.sum()), int(high.sum())))

    # 1) 参考算子：低应力组
    R0, R1, G0, G1 = estimate_corpus_base_matrices_control(
        x[low].unsqueeze(-1), channel_names=CH, lmbda_law=0.05, integrator_prior=True)
    V0 = torch.eye(M, dtype=torch.float64) - G0
    V1 = -G1

    # 2) 逐窗归一化残差
    def residual(w):
        xx = w                                 # [60,28]
        res = (xx[1:] @ V0.T + xx[:-1] @ V1.T)
        return float((res ** 2).sum() / max((xx ** 2).sum(), 1e-12))

    r_low = np.array([residual(x[i]) for i in np.flatnonzero(low)])
    r_high = np.array([residual(x[i]) for i in np.flatnonzero(high)])
    print("### 归一化残差：low 中位=%.4f (p25 %.4f, p75 %.4f) | high 中位=%.4f (p25 %.4f, p75 %.4f)"
          % (np.median(r_low), *np.percentile(r_low, [25, 75]),
             np.median(r_high), *np.percentile(r_high, [25, 75])))
    # 判别力：以 low 组 p95 为阈值，high 组超标比例
    thr = np.percentile(r_low, 95)
    print("### 判别：阈值=low p95=%.4f → high 组超标率 %.1f%%，low 组超标率 %.1f%%"
          % (thr, 100 * float((r_high > thr).mean()), 100 * float((r_low > thr).mean())))

    # 3) 分组重辨识谱半径
    for label, m in (("low", low), ("high", high)):
        R0b, R1b, G0b, G1b = estimate_corpus_base_matrices_control(
            x[m].unsqueeze(-1), channel_names=CH, lmbda_law=0.05, integrator_prior=True)
        V0b = torch.eye(M, dtype=torch.float64) - G0b
        U0b = torch.linalg.inv(V0b)
        A_r = -(-G1b) @ U0b
        rho = float(torch.linalg.eigvals(A_r).abs().max())
        rot_coup = float(G0b[24:28, 24:28].abs().sum())
        print("### [%s] 谱半径 ρ(A_r)=%.3f  转子块耦合 Σ|G0[24:28,24:28]|=%.3f"
              % (label, rho, rot_coup))

    print("### DONE")


if __name__ == "__main__":
    main()
