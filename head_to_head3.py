# -*- coding: utf-8 -*-
"""head_to_head3.py -- 结构化 VARX(1) 因果算子 vs Codex FIR（协议对齐）

我方核来源：每 config
  (G0,G1) 闭式辨识（module2_control，领域序+积分先验）→ A_r 行侧传播
  B = lstsq(命令增量 du → 标准化状态增量 dx)  [6,28] 输入映射
  脉冲响应核 r_0 = B[j]，r_l = r_{l-1} @ A_r
  上下文线性回归（7 维）→ 测试 config 核 → 卷积预测。
与 Codex 唯一差别 = 核的获取方式：结构因果辨识(VARX(1)+先验) vs 反卷积 FIR。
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
EVAL = [6, 7, 8, 12, 13, 14, 15, 16, 17]


def score(pred, truth):
    residual = pred - truth
    denom = np.sum((truth - truth.mean(axis=(0, 1), keepdims=True)) ** 2)
    return dict(delta_R2=float(1 - np.sum(residual ** 2) / denom) if denom > 1e-20 else None,
                MAE=float(abs(residual).mean()), max_error=float(abs(residual).max()))


def main():
    z = np.load(os.path.join(E2, "seed_1106", "long_steps.npz"))
    post = torch.from_numpy(z["post"].astype(np.float64))
    fact = torch.from_numpy(z["factual"].astype(np.float64))
    applied = torch.from_numpy(z["applied_target"].astype(np.float64))
    fact_applied = torch.from_numpy(z["factual_applied_target"].astype(np.float64))
    meta = z["metadata"]
    schema = json.load(open(os.path.join(E2, "seed_1106", "schema.json"), encoding="utf-8"))
    delta = post - fact
    H = post.shape[1]
    M = len(CH)

    tr_mask = meta[:, 0] < 40
    te_mask = ~tr_mask
    mu = delta[tr_mask].mean(dim=(0, 1), keepdim=True)
    sd = delta[tr_mask].std(dim=(0, 1), keepdim=True).clamp(min=1e-9)
    dstd = (delta - mu) / sd
    contexts = np.array([[1., *c["target"][:5], c["height"]] for c in schema["conditions"]])

    kernels = {j: [] for j in range(6)}
    for config in range(40):
        sel = tr_mask & (meta[:, 0] == config)
        x = dstd[sel]                                              # [N,60,28]
        dx = x[:, 1:] - x[:, :-1]                                  # [N,59,28] 标准化状态增量
        # 命令增量（标准化到各关节通道尺度）
        cmd = (applied[sel] - fact_applied[sel]).numpy()           # [N,60,6]
        du = np.diff(np.concatenate([np.zeros((cmd.shape[0], 1, 6)), cmd], axis=1), axis=1)
        du_std = du / sd[0, 0, :6].numpy()                         # [N,60,6]
        DU = du_std[:, :59, :].reshape(-1, 6)
        DX = dx.reshape(-1, 28).numpy()
        B = np.linalg.lstsq(DU, DX, rcond=None)[0]                 # [6,28]
        R0, R1, G0, G1 = estimate_corpus_base_matrices_control(
            x.unsqueeze(-1), channel_names=CH, lmbda_law=0.05, integrator_prior=True)
        V0 = torch.eye(M, dtype=torch.float64) - G0
        U0 = torch.linalg.inv(V0)
        A_r = -(-G1) @ U0
        for j in range(6):
            imp = torch.zeros((H, M), dtype=torch.float64)
            row = torch.from_numpy(B[j])                           # 标准化响应/单位标准化命令增量
            for l in range(H):
                imp[l] = row
                row = row @ A_r
            kernels[j].append(imp.numpy().reshape(-1))

    models = {j: np.linalg.lstsq(contexts[:40], np.stack(kernels[j]), rcond=None)[0] for j in range(6)}

    step_pred, step_true = [], []
    for i in np.flatnonzero(te_mask):
        config, joint = int(meta[i, 0]), int(meta[i, 1])
        ker = (contexts[config] @ models[joint]).reshape(H, M)     # 标准化核/单位标准化命令增量
        dose_raw = applied[i] - fact_applied[i]
        du = np.diff(np.concatenate([np.zeros((1, 6)), dose_raw.numpy()], axis=0), axis=0)
        # 物理单位核：ker_phys = ker * sd / sd_joint（响应/单位物理命令增量）
        ker_phys = ker * sd[0, 0].numpy() / sd[0, 0, joint].item()
        pred = np.zeros((H, M))
        for k in range(H):
            if abs(du[k, joint]) > 1e-12:
                pred[k:] += ker_phys[:H - k] * du[k, joint]
        step_pred.append(pred)
        step_true.append(delta[i].numpy())
    step_pred = np.stack(step_pred)
    step_true = np.stack(step_true)

    mine = {}
    for name, idx in [("position_m", slice(0, 3)), ("attitude_rad", slice(3, 6)),
                      ("body_rate_rad_s", slice(6, 9))]:
        mine["short_" + name] = score(step_pred[:, :8, EVAL][:, :, idx], step_true[:, :8, EVAL][:, :, idx])
        mine["long_step_" + name] = score(step_pred[:, :, EVAL][:, :, idx], step_true[:, :, EVAL][:, :, idx])
    codex = json.load(open(os.path.join(E2, "analysis_1106", "report.json"), encoding="utf-8"))["metrics"]

    print("%-26s %12s %12s" % ("指标", "我方(VARX1结构)", "Codex(FIR)"))
    for k in ("short_position_m", "long_step_position_m", "short_attitude_rad",
              "long_step_attitude_rad", "short_body_rate_rad_s", "long_step_body_rate_rad_s"):
        print("%-26s %11.5fΔR² %11.5fΔR²" % (k, mine[k]["delta_R2"], codex[k]["delta_R2"]))
        print("%-26s MAE %.3e | max %.3e   MAE %.3e | max %.3e" % (
            "", mine[k]["MAE"], mine[k]["max_error"], codex[k]["MAE"], codex[k]["max_error"]))

    os.makedirs(os.path.join(E2, "e1_head2head"), exist_ok=True)
    json.dump({"mine_varx1": mine, "codex": codex},
              open(os.path.join(E2, "e1_head2head", "h2h3.json"), "w", encoding="utf-8"), indent=2)
    print("### 已存 e1_head2head/h2h3.json")
    print("### DONE")


if __name__ == "__main__":
    main()
