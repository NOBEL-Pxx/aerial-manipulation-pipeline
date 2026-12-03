# -*- coding: utf-8 -*-
"""e3_compare.py -- 饱和(seed_1106) vs 不饱和(seed_2106) 的 E3 检测器对比

同 e3_detect.py 机制，加对照组：
  1) 体制验证：两语料的桨/力矩通道统计（不饱和组应远离 10 N 上限、δpk 更小）
  2) 线性残差：同一参考算子（不饱和组辨识）下，两组逐窗归一化残差分布
  3) 谱半径：分组重辨识 ρ(A_r)（不饱和应远离 1）
  4) 判别阈值：以不饱和组 p95 为界，饱和组超标率（预注册：≥50%）
"""
import os
import sys
import numpy as np
import torch

BASE = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划"
E2_SAT = os.path.join(BASE, "results", "causal_yaw90_e2", "seed_1106")
E2_UNSAT = os.path.join(BASE, "results", "causal_yaw90_unsat", "seed_2106")
if len(sys.argv) >= 3:
    E2_SAT, E2_UNSAT = sys.argv[1], sys.argv[2]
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


def load(folder):
    z = np.load(os.path.join(folder, "long_steps.npz"))
    post = torch.from_numpy(z["post"].astype(np.float64))
    fact = torch.from_numpy(z["factual"].astype(np.float64))
    meta = z["metadata"]
    delta = post - fact
    tr = meta[:, 0] < 40
    mu = delta[tr].mean(dim=(0, 1), keepdim=True)
    sd = delta[tr].std(dim=(0, 1), keepdim=True).clamp(min=1e-9)
    return post, fact, delta, meta, mu, sd


def main():
    sat = load(E2_SAT)
    unsat = load(E2_UNSAT)
    post_s, fact_s, d_s, meta_s, mu_s, sd_s = sat
    post_u, fact_u, d_u, meta_u, mu_u, sd_u = unsat

    # 1) 体制验证（不饱和组应与饱和组同体制分配不同：yaw arm 0.10 vs 0.07）
    for label, post in (("饱和(0.07)", post_s), ("不饱和(0.10)", post_u)):
        rot = post[:, :, 24:28]
        tq = post[:, :, 21:24]
        delta_rot = np.diff(rot.numpy(), axis=1)
        print("### [%s] 桨 mean=%.3f 每窗max桨 p50=%.3f p90=%.3f | 桨增量|δ| p90=%.3f | 力矩RMS=%.4f"
              % (label, rot.mean(), *np.percentile(rot.amax(dim=(1, 2)).numpy(), [50, 90]),
                 float(np.percentile(abs(delta_rot), 90)), tq.std()))

    # 参考算子：不饱和组
    x_u = ((d_u[meta_u[:, 0] < 40] - mu_u) / sd_u)
    R0, R1, G0, G1 = estimate_corpus_base_matrices_control(
        x_u.unsqueeze(-1), channel_names=CH, lmbda_law=0.05, integrator_prior=True)
    V0 = torch.eye(M, dtype=torch.float64) - G0
    V1 = -G1

    def residual(x_std):
        xx = x_std
        res = xx[1:] @ V0.T + xx[:-1] @ V1.T
        return float((res ** 2).sum() / max((xx ** 2).sum(), 1e-12))

    r_sat = np.array([residual((d_s[i] - mu_s) / sd_s) for i in range(d_s.shape[0])])
    r_unsat = np.array([residual((d_u[i] - mu_u) / sd_u) for i in range(d_u.shape[0])])
    print("### 残差：饱和组 中位=%.4f (p25 %.4f, p75 %.4f) | 不饱和组 中位=%.4f (p25 %.4f, p75 %.4f)"
          % (np.median(r_sat), *np.percentile(r_sat, [25, 75]),
             np.median(r_unsat), *np.percentile(r_unsat, [25, 75])))
    thr = np.percentile(r_unsat, 95)
    print("### 判别（阈值=不饱和 p95=%.4f）：饱和组超标率 %.1f%%（预注册 ≥50%%），不饱和组 %.1f%%"
          % (thr, 100 * float((r_sat > thr).mean()), 100 * float((r_unsat > thr).mean())))

    # 谱半径分组重辨识
    for label, d, meta, mu, sd in (("饱和", d_s, meta_s, mu_s, sd_s), ("不饱和", d_u, meta_u, mu_u, sd_u)):
        x = ((d[meta[:, 0] < 40] - mu) / sd).unsqueeze(-1)
        R0b, R1b, G0b, G1b = estimate_corpus_base_matrices_control(
            x, channel_names=CH, lmbda_law=0.05, integrator_prior=True)
        V0b = torch.eye(M, dtype=torch.float64) - G0b
        U0b = torch.linalg.inv(V0b)
        A_r = -(-G1b) @ U0b
        rho = float(torch.linalg.eigvals(A_r).abs().max())
        print("### [%s] 谱半径 ρ(A_r)=%.3f" % (label, rho))
    print("### DONE")


if __name__ == "__main__":
    main()
