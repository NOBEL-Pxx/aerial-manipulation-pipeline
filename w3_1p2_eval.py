# -*- coding: utf-8 -*-
"""w3_1p2_eval.py -- 1.2 W3 上下文条件化算子正式评估（预注册口径，protocol 先行）

判据（protocol.json 预注册）：
  primary   留出配置响应预测 ΔR² = R²(条件化) − R²(池化) ≥ 0.3（3 seed 平均）；
            一步传播 x̂(t+1) = inv(I−G0)·G1·x(t)，标准化空间，逐窗逐步聚合（validate_prior 口径）
  secondary 边权归一化 MSE 改善 ≥5×；块召回 ≥6/8 不变坏
口径：per-config 辨识族（50 配置 × 12 窗，lmbda 0.05 + 积分先验）→ 7 维上下文
线性边权回归（40 训练配置）→ 10 留出配置预测；只用 E1 冻结语料，不重新采集。
"""
import json
import sys
from pathlib import Path

import numpy as np
import torch

ROOT = Path(__file__).resolve().parent
OUT = ROOT / 'results' / 'w3_conditioned_1p2'
E2 = ROOT / 'results' / 'causal_yaw90_e2'
CORE = Path(r'C:\Users\Administrator\Downloads\CausalPhi_CVPR\core')
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(CORE))

from module2_control import estimate_corpus_base_matrices_control  # noqa: E402

CH = ["joint_pan", "joint_lift", "joint_elbow", "joint_wrist_flex", "joint_wrist_roll",
      "joint_gripper", "pos_x", "pos_y", "pos_z", "vel_x", "vel_y", "vel_z",
      "roll", "pitch", "yaw", "rate_x", "rate_y", "rate_z",
      "com_x", "com_y", "com_z", "torque_x", "torque_y", "torque_z",
      "rotor_0", "rotor_1", "rotor_2", "rotor_3"]
M = len(CH)
BLOCKS_G0 = [(("torque_x", "torque_y", "torque_z"), ("rate_x", "rate_y", "rate_z")),
             (("rotor_0", "rotor_1", "rotor_2", "rotor_3"), ("rate_x", "rate_y", "rate_z"))]
BLOCKS_G1 = [(("torque_x", "torque_y", "torque_z"), ("rate_x", "rate_y", "rate_z")),
             (("rate_x", "rate_y", "rate_z"), ("roll", "pitch", "yaw")),
             (("roll", "pitch", "yaw"), ("vel_x", "vel_y", "vel_z")),
             (("vel_x", "vel_y", "vel_z"), ("pos_x", "pos_y", "pos_z"))]
ALSO_G1 = [(("joint_pan", "joint_lift", "joint_elbow", "joint_wrist_flex",
             "joint_wrist_roll", "joint_gripper"), ("torque_x", "torque_y", "torque_z")),
           (("com_x", "com_y", "com_z"), ("torque_x", "torque_y", "torque_z"))]
IDX = {c: i for i, c in enumerate(CH)}


def pair_recall(g, blocks, thr=0.08):
    hits, detail = 0, []
    for srcs, dsts in blocks:
        mx = max(abs(g[IDX[s], IDX[d]]) for s in srcs for d in dsts)
        detail.append(float(mx))
        hits += int(mx > thr)
    return hits, len(blocks), detail


def one_step_r2(G0, G1, xs):
    """validate_prior 口径：x(t+1) = inv(I−G0)·G1·x(t)，逐窗逐步平均 R²。"""
    V0 = torch.eye(M, dtype=torch.float64) - torch.from_numpy(G0)
    A = torch.linalg.inv(V0) @ torch.from_numpy(G1)
    r2s = []
    for n in range(xs.shape[0]):
        x = xs[n]
        for t in range(x.shape[0] - 1):
            pred = A @ x[t]
            true = x[t + 1]
            ss = ((true - pred) ** 2).sum() / ((true - true.mean()) ** 2).sum()
            r2s.append(1.0 - float(ss))
    return float(np.mean(r2s))


def identify(windows):
    R0, R1, G0, G1 = estimate_corpus_base_matrices_control(
        windows, channel_names=CH, lmbda_law=0.05, integrator_prior=True)
    return G0.numpy(), G1.numpy()


def evaluate_seed(seed):
    z = np.load(E2 / ('seed_%d' % seed) / 'long_steps.npz')
    schema = json.loads((E2 / ('seed_%d' % seed) / 'schema.json').read_text(encoding='utf-8'))
    post = torch.from_numpy(z['post'].astype(np.float64))
    fact = torch.from_numpy(z['factual'].astype(np.float64))
    meta = z['metadata']
    delta = post - fact
    mu = delta.mean(dim=(0, 1), keepdim=True)
    sd = delta.std(dim=(0, 1), keepdim=True).clamp(min=1e-9)
    dstd = (delta - mu) / sd
    contexts = np.array([[1., *c['target'][:5], c['height']] for c in schema['conditions']])
    train, test = list(range(40)), list(range(40, 50))

    # 逐配置辨识族（50 配置 × 12 窗）
    graphs = {}
    for cfg in range(50):
        sel = meta[:, 0] == cfg
        graphs[cfg] = identify(dstd[sel].unsqueeze(-1))

    # 上下文线性边权回归（40 训练配置）
    B = {}
    for i in range(M):
        for j in range(M):
            v0 = np.array([graphs[c][0][i, j] for c in train])
            v1 = np.array([graphs[c][1][i, j] for c in train])
            B[(0, i, j)] = np.linalg.lstsq(contexts[train], v0, rcond=None)[0]
            B[(1, i, j)] = np.linalg.lstsq(contexts[train], v1, rcond=None)[0]

    def predict(cfg):
        g0 = np.array([[contexts[cfg] @ B[(0, i, j)] for j in range(M)] for i in range(M)])
        g1 = np.array([[contexts[cfg] @ B[(1, i, j)] for j in range(M)] for i in range(M)])
        return g0, g1

    # 池化图（40 训练配置池化辨识）
    pooled_sel = np.isin(meta[:, 0], train)
    G0p, G1p = identify(dstd[pooled_sel].unsqueeze(-1))

    # 留出配置三口径评估
    r2_pool, r2_cond = [], []
    mse_pool = mse_cond = tot = 0.0
    recall_cond = []
    for c in test:
        sel = meta[:, 0] == c
        te = dstd[sel].unsqueeze(-1)
        r2_pool.append(one_step_r2(G0p, G1p, te))
        g0c, g1c = predict(c)
        r2_cond.append(one_step_r2(g0c, g1c, te))
        g0t, g1t = graphs[c]
        mse_pool += np.sum((G0p - g0t) ** 2) + np.sum((G1p - g1t) ** 2)
        mse_cond += np.sum((g0c - g0t) ** 2) + np.sum((g1c - g1t) ** 2)
        tot += np.sum(g0t ** 2) + np.sum(g1t ** 2)
        b0 = pair_recall(g0c, BLOCKS_G0)
        b1 = pair_recall(g1c, BLOCKS_G1)
        ba = pair_recall(g1c, ALSO_G1)
        recall_cond.append(b0[0] + b1[0] + ba[0])
    return dict(seed=seed,
                r2_pool=float(np.mean(r2_pool)), r2_cond=float(np.mean(r2_cond)),
                delta_r2=float(np.mean(r2_cond) - np.mean(r2_pool)),
                mse_pool=float(mse_pool / tot), mse_cond=float(mse_cond / tot),
                mse_ratio=float(mse_pool / max(mse_cond, 1e-12)),
                recall_cond=recall_cond, recall_mean=float(np.mean(recall_cond)))


def main():
    assert (OUT / 'protocol.json').exists(), 'protocol 必须先预注册'
    if (OUT / 'result.json').exists():
        raise RuntimeError('Refusing overwrite')
    seeds = [1106, 1107, 1108]
    rows = [evaluate_seed(s) for s in seeds]
    d_r2 = float(np.mean([r['delta_r2'] for r in rows]))
    report = dict(task='1.2 W3 conditioned causal operator (pre-registered)',
                  protocol='results/w3_conditioned_1p2/protocol.json',
                  seeds=rows,
                  primary=dict(delta_r2_3seed_mean=d_r2, gate_ge_0p3=d_r2 >= 0.3),
                  secondary=dict(mse_ratio_3seed=float(np.mean([r['mse_ratio'] for r in rows])),
                                 mse_ratio_ge_5x=all(r['mse_ratio'] >= 5 for r in rows),
                                 recall_3seed_mean=float(np.mean([r['recall_mean'] for r in rows])),
                                 recall_ge_6_8=all(r['recall_mean'] >= 6 for r in rows)),
                  note='primary gate is response-prediction dR2>=0.3 per roadmap 1.2; '
                       'old W3 single-seed evidence says operator response prediction is weak '
                       '(graph != fitting), negative result is recorded honestly if not met')
    (OUT / 'result.json').write_text(json.dumps(report, indent=2), encoding='utf-8')
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
