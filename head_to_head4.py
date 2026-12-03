# -*- coding: utf-8 -*-
"""head_to_head4.py -- 图掩码 FIR vs 无掩码 FIR：样本效率曲线

假设：因果图结构（8/8 块，module2_control 辨识）作为 FIR 核的通道掩码 =
   只拟合"图内可达"通道。训练 config 从 40 减到 5 时，图掩码版应退化更慢。
协议：与 analyze_causal_yaw90_e2.py 完全一致（同反卷积、同上下文回归、同 score）。
"""
import os
import sys
import json
import numpy as np
import torch
from scipy.linalg import toeplitz, solve_triangular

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
M = len(CH)


def score(pred, truth):
    residual = pred - truth
    denom = np.sum((truth - truth.mean(axis=(0, 1), keepdims=True)) ** 2)
    return dict(delta_R2=float(1 - np.sum(residual ** 2) / denom) if denom > 1e-20 else None,
                MAE=float(abs(residual).mean()), max_error=float(abs(residual).max()))


def fir_response(step_kernel, dose):
    increments = np.diff(np.r_[0., dose])
    return np.stack([np.convolve(increments, step_kernel[:, j])[:len(dose)]
                     for j in range(step_kernel.shape[1])], axis=1)


def reachability_mask(G0, G1, thr=0.08):
    """每个关节 j 的可达通道集合（并图 BFS，含自身）"""
    adj = (np.abs(G0.numpy()) > thr) | (np.abs(G1.numpy()) > thr)
    masks = []
    for j in range(6):
        seen = {j}
        frontier = [j]
        while frontier:
            src = frontier.pop()
            for dst in np.flatnonzero(adj[src]):
                if dst not in seen:
                    seen.add(int(dst))
                    frontier.append(int(dst))
        m = np.zeros(M, dtype=bool)
        m[list(seen)] = True
        masks.append(m)
    return masks


def main():
    z = np.load(os.path.join(E2, "seed_1106", "long_steps.npz"))
    post = torch.from_numpy(z["post"].astype(np.float64))
    fact = torch.from_numpy(z["factual"].astype(np.float64))
    applied = z["applied_target"]
    fact_applied = z["factual_applied_target"]
    meta = z["metadata"]
    schema = json.load(open(os.path.join(E2, "seed_1106", "schema.json"), encoding="utf-8"))
    delta = post - fact
    H = post.shape[1]
    contexts = np.array([[1., *c["target"][:5], c["height"]] for c in schema["conditions"]])

    # 1) 图结构：全部训练窗池化辨识（与 e1_longsteps 同款）
    tr_mask = meta[:, 0] < 40
    mu = delta[tr_mask].mean(dim=(0, 1), keepdim=True)
    sd = delta[tr_mask].std(dim=(0, 1), keepdim=True).clamp(min=1e-9)
    R0, R1, G0, G1 = estimate_corpus_base_matrices_control(
        ((delta[tr_mask] - mu) / sd).unsqueeze(-1), channel_names=CH,
        lmbda_law=0.05, integrator_prior=True)
    masks = reachability_mask(G0, G1)
    print("### 图掩码每关节保留通道数: %s（共 28）" % [int(m.sum()) for m in masks])

    # 2) 每 config 反卷积核（同 Codex）
    kernels = {j: [] for j in range(6)}
    for config in range(40):
        for joint in range(6):
            plus = np.flatnonzero((meta[:, 0] == config) & (meta[:, 1] == joint) & (meta[:, 2] == 1))[0]
            minus = np.flatnonzero((meta[:, 0] == config) & (meta[:, 1] == joint) & (meta[:, 2] == -1))[0]
            u = applied[plus, :, joint] - applied[minus, :, joint]
            du = np.diff(np.r_[0., u])
            matrix = np.tril(toeplitz(du))
            kernels[joint].append(
                solve_triangular(matrix, post[plus].numpy() - post[minus].numpy(), lower=True))

    # 3) 训练规模扫描
    print("%-14s %-14s %12s %12s %12s" % ("train_configs", "变体", "pos ΔR²", "att ΔR²", "rate ΔR²"))
    results = {}
    for K in (40, 20, 10, 5):
        for variant in ("FIR", "图掩码FIR"):
            models = {}
            for joint in range(6):
                ks = [kernels[joint][c].copy() for c in range(K)]
                if variant == "图掩码FIR":
                    for k in ks:
                        k[:, ~masks[joint]] = 0.0
                models[joint] = np.linalg.lstsq(contexts[:K], np.stack(ks).reshape(K, -1), rcond=None)[0]
            step_pred, step_true = [], []
            for i in np.flatnonzero(meta[:, 0] >= 40):
                config, joint = int(meta[i, 0]), int(meta[i, 1])
                kernel = (contexts[config] @ models[joint]).reshape(H, M)
                dose = applied[i, :, joint] - fact_applied[i, :, joint]
                step_pred.append(fir_response(kernel, dose))
                step_true.append(delta[i].numpy())
            step_pred = np.stack(step_pred)
            step_true = np.stack(step_true)
            out = {}
            for name, idx in [("position_m", slice(0, 3)), ("attitude_rad", slice(3, 6)),
                              ("body_rate_rad_s", slice(6, 9))]:
                out[name] = score(step_pred[:, :, EVAL][:, :, idx], step_true[:, :, EVAL][:, :, idx])
            results[(K, variant)] = out
            print("%-14d %-14s %11.5f %11.5f %11.5f" % (K, variant,
                  out["position_m"]["delta_R2"], out["attitude_rad"]["delta_R2"],
                  out["body_rate_rad_s"]["delta_R2"]))

    json.dump({str(k): v for k, v in results.items()},
              open(os.path.join(E2, "e1_head2head", "h2h4.json"), "w", encoding="utf-8"), indent=2)
    print("### 已存 e1_head2head/h2h4.json")
    print("### DONE")


if __name__ == "__main__":
    main()
