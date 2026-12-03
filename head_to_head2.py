# -*- coding: utf-8 -*-
"""head_to_head2.py -- 上下文条件化因果算子 vs Codex FIR（协议完全对齐）

唯一变量 = 每 config 阶跃核的来源：
  Codex：直接反卷积（solve_triangular）实际施加的命令差 → FIR 核
  我方：每 config 跑 module2_control 闭式辨识 → 从 (G0,G1) 解析出脉冲响应核
  两者都做 contexts @ models[joint] 的 7 维上下文线性回归，再卷积预测。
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
    dstd = ((delta - mu) / sd)

    contexts = np.array([[1., *c["target"][:5], c["height"]] for c in schema["conditions"]])

    # 1) 每 config 辨识 + 解析脉冲响应核（我方核）
    kernels = {j: [] for j in range(6)}
    for config in range(40):
        sel = tr_mask & (meta[:, 0] == config)
        R0, R1, G0, G1 = estimate_corpus_base_matrices_control(
            dstd[sel].unsqueeze(-1), channel_names=CH, lmbda_law=0.05, integrator_prior=True)
        V0 = torch.eye(M, dtype=torch.float64) - G0
        U0 = torch.linalg.inv(V0)
        A_r = -(-G1) @ U0
        for j in range(6):
            imp = torch.zeros((H, M), dtype=torch.float64)
            row = U0[j, :].clone()
            for l in range(H):
                imp[l] = row
                row = row @ A_r
            kernels[j].append(imp.numpy().reshape(-1))         # [60*28]
    # 2) 上下文线性回归（与 Codex models 同构）
    models = {j: np.linalg.lstsq(contexts[:40], np.stack(kernels[j]), rcond=None)[0] for j in range(6)}

    # 3) 测试窗预测
    step_pred, step_true = [], []
    for i in np.flatnonzero(te_mask):
        config, joint = int(meta[i, 0]), int(meta[i, 1])
        ker = (contexts[config] @ models[joint]).reshape(H, M)              # 标准化脉冲响应
        dose_raw = applied[i] - fact_applied[i]
        du = np.diff(np.concatenate([np.zeros((1, 6)), dose_raw.numpy()], axis=0), axis=0)
        pred = np.zeros((H, M))
        for k in range(H):
            if abs(du[k, joint]) > 1e-12:
                pred[k:] += ker[:H - k] * (du[k, joint] / sd[0, 0, joint].item())
        step_pred.append(pred * sd[0, 0].numpy())
        step_true.append(delta[i].numpy())
    step_pred = np.stack(step_pred)
    step_true = np.stack(step_true)

    mine = {}
    for name, idx in [("position_m", slice(0, 3)), ("attitude_rad", slice(3, 6)),
                      ("body_rate_rad_s", slice(6, 9))]:
        mine["short_" + name] = score(step_pred[:, :8, EVAL][:, :, idx], step_true[:, :8, EVAL][:, :, idx])
        mine["long_step_" + name] = score(step_pred[:, :, EVAL][:, :, idx], step_true[:, :, EVAL][:, :, idx])
    codex = json.load(open(os.path.join(E2, "analysis_1106", "report.json"), encoding="utf-8"))["metrics"]

    print("%-26s %12s %12s" % ("指标", "我方(条件化因果)", "Codex(FIR)"))
    for k in ("short_position_m", "long_step_position_m", "short_attitude_rad",
              "long_step_attitude_rad", "short_body_rate_rad_s", "long_step_body_rate_rad_s"):
        print("%-26s %11.5fΔR² %11.5fΔR²" % (k, mine[k]["delta_R2"], codex[k]["delta_R2"]))
        print("%-26s MAE %.3e | max %.3e   MAE %.3e | max %.3e" % (
            "", mine[k]["MAE"], mine[k]["max_error"], codex[k]["MAE"], codex[k]["max_error"]))

    os.makedirs(os.path.join(E2, "e1_head2head"), exist_ok=True)
    json.dump({"mine_conditioned": mine, "codex": codex},
              open(os.path.join(E2, "e1_head2head", "h2h2.json"), "w", encoding="utf-8"), indent=2)
    np.savez(os.path.join(E2, "e1_head2head", "h2h2.npz"), step_prediction=step_pred, step_truth=step_true)
    print("### 已存 e1_head2head/h2h2.{npz,json}")
    print("### DONE")


if __name__ == "__main__":
    main()
