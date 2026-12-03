# -*- coding: utf-8 -*-
"""w3_1p2_eval_v2.py -- 1.2 v2：超越朴素线性插值的条件化变体 + 响应预测天花板诊断

protocol.json 预注册（跑前落盘）。五个变体（A 池化基线 / B 朴素 lstsq / C 脊回归
验证选 λ / D 物理边掩码条件化 / E 逐配置真值图天花板），3 seeds，held-out 40-49
只报数、任何超参只用 train(0-31)+val(32-39) 选。只读 E1 冻结语料。
"""
import json
import sys
from pathlib import Path

import numpy as np
import torch

ROOT = Path(__file__).resolve().parent
OUT = ROOT / 'results' / 'w3_conditioned_1p2_v2'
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
IDX = {c: i for i, c in enumerate(CH)}
TQ, RT, AT, VL, PS, JN, CM, RO = (list(range(21, 24)), list(range(15, 18)),
                                  list(range(12, 15)), list(range(9, 12)),
                                  list(range(6, 9)), list(range(0, 6)),
                                  list(range(18, 21)), list(range(24, 28)))
# 物理块边集（84 条）：G0: 力矩→角速度 9 + 桨→角速度 12；G1: 力矩→角速度 9、
# 角速度→姿态 9、姿态→速度 9、速度→位置 9、关节→力矩 18、CoM→力矩 9
PHYS_G0 = [(s, d) for s in TQ + RO for d in RT]
PHYS_G1 = [(s, d) for s in TQ for d in RT] + [(s, d) for s in RT for d in AT] \
          + [(s, d) for s in AT for d in VL] + [(s, d) for s in VL for d in PS] \
          + [(s, d) for s in JN for d in TQ] + [(s, d) for s in CM for d in TQ]
BLOCKS_G0 = [(("torque_x", "torque_y", "torque_z"), ("rate_x", "rate_y", "rate_z")),
             (("rotor_0", "rotor_1", "rotor_2", "rotor_3"), ("rate_x", "rate_y", "rate_z"))]
BLOCKS_G1 = [(("torque_x", "torque_y", "torque_z"), ("rate_x", "rate_y", "rate_z")),
             (("rate_x", "rate_y", "rate_z"), ("roll", "pitch", "yaw")),
             (("roll", "pitch", "yaw"), ("vel_x", "vel_y", "vel_z")),
             (("vel_x", "vel_y", "vel_z"), ("pos_x", "pos_y", "pos_z"))]
ALSO_G1 = [(("joint_pan", "joint_lift", "joint_elbow", "joint_wrist_flex",
             "joint_wrist_roll", "joint_gripper"), ("torque_x", "torque_y", "torque_z")),
           (("com_x", "com_y", "com_z"), ("torque_x", "torque_y", "torque_z"))]


def pair_recall(g, blocks, thr=0.08):
    hits = 0
    for srcs, dsts in blocks:
        hits += int(max(abs(g[IDX[s], IDX[d]]) for s in srcs for d in dsts) > thr)
    return hits


def one_step_r2(G0, G1, xs):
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


def ridge_coefs(X, y, lam):
    """每边脊回归闭式：β=(XᵀX+λI)⁻¹Xᵀy，X 已含截距列。"""
    d = X.shape[1]
    return np.linalg.solve(X.T @ X + lam * np.eye(d), X.T @ y)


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
    train, val, held = list(range(0, 32)), list(range(32, 40)), list(range(40, 50))

    graphs = {}
    for cfg in range(50):
        sel = meta[:, 0] == cfg
        graphs[cfg] = identify(dstd[sel].unsqueeze(-1))

    def windows_of(cfgs):
        return dstd[np.isin(meta[:, 0], cfgs)].unsqueeze(-1)

    # A: 池化（0-39 配置，40 配置与 v1 可比）
    G0p, G1p = identify(windows_of(list(range(40))))
    r2 = {}
    for c in held:
        te = dstd[meta[:, 0] == c].unsqueeze(-1)
        r2.setdefault('A_pool', []).append(one_step_r2(G0p, G1p, te))

    # B: 朴素上下文线性（train 32 配置拟合）
    B = {}
    for i in range(M):
        for j in range(M):
            v0 = np.array([graphs[c][0][i, j] for c in train])
            v1 = np.array([graphs[c][1][i, j] for c in train])
            B[(0, i, j)] = np.linalg.lstsq(contexts[train], v0, rcond=None)[0]
            B[(1, i, j)] = np.linalg.lstsq(contexts[train], v1, rcond=None)[0]

    def predict_B(cfg):
        g0 = np.array([[contexts[cfg] @ B[(0, i, j)] for j in range(M)] for i in range(M)])
        g1 = np.array([[contexts[cfg] @ B[(1, i, j)] for j in range(M)] for i in range(M)])
        return g0, g1

    for c in held:
        g0c, g1c = predict_B(c)
        r2.setdefault('B_lstsq', []).append(
            one_step_r2(g0c, g1c, dstd[meta[:, 0] == c].unsqueeze(-1)))

    # C: 脊回归，λ 按验证配置响应 R² 选（每边闭式）
    lams = [1e-3, 1e-2, 0.1, 1.0, 10.0]
    Xtr = contexts[train]
    val_r2_by_lam = {}
    for lam in lams:
        Bl = {}
        for i in range(M):
            for j in range(M):
                Bl[(0, i, j)] = ridge_coefs(Xtr, np.array([graphs[c][0][i, j] for c in train]), lam)
                Bl[(1, i, j)] = ridge_coefs(Xtr, np.array([graphs[c][1][i, j] for c in train]), lam)

        def predict_C(cfg):
            g0 = np.array([[contexts[cfg] @ Bl[(0, i, j)] for j in range(M)] for i in range(M)])
            g1 = np.array([[contexts[cfg] @ Bl[(1, i, j)] for j in range(M)] for i in range(M)])
            return g0, g1
        rv = [one_step_r2(*predict_C(c), dstd[meta[:, 0] == c].unsqueeze(-1)) for c in val]
        val_r2_by_lam[lam] = float(np.mean(rv))
    best_lam = max(val_r2_by_lam, key=val_r2_by_lam.get)
    Bl = {}
    for i in range(M):
        for j in range(M):
            Bl[(0, i, j)] = ridge_coefs(Xtr, np.array([graphs[c][0][i, j] for c in train]), best_lam)
            Bl[(1, i, j)] = ridge_coefs(Xtr, np.array([graphs[c][1][i, j] for c in train]), best_lam)

    def predict_C(cfg):
        g0 = np.array([[contexts[cfg] @ Bl[(0, i, j)] for j in range(M)] for i in range(M)])
        g1 = np.array([[contexts[cfg] @ Bl[(1, i, j)] for j in range(M)] for i in range(M)])
        return g0, g1
    for c in held:
        g0c, g1c = predict_C(c)
        r2.setdefault('C_ridge_val', []).append(
            one_step_r2(g0c, g1c, dstd[meta[:, 0] == c].unsqueeze(-1)))

    # D: 物理边掩码条件化（84 条物理边上下文线性，其余边取池化值）
    BD = {}
    for k, edges in ((0, PHYS_G0), (1, PHYS_G1)):
        for (i, j) in edges:
            v = np.array([graphs[c][k][i, j] for c in train])
            BD[(k, i, j)] = np.linalg.lstsq(contexts[train], v, rcond=None)[0]

    def predict_D(cfg):
        g0, g1 = G0p.copy(), G1p.copy()
        for (i, j) in PHYS_G0:
            g0[i, j] = contexts[cfg] @ BD[(0, i, j)]
        for (i, j) in PHYS_G1:
            g1[i, j] = contexts[cfg] @ BD[(1, i, j)]
        return g0, g1
    for c in held:
        g0c, g1c = predict_D(c)
        r2.setdefault('D_masked', []).append(
            one_step_r2(g0c, g1c, dstd[meta[:, 0] == c].unsqueeze(-1)))

    # E: 天花板——逐配置真值图在其自身窗口上的响应 R²
    for c in held:
        g0t, g1t = graphs[c]
        r2.setdefault('E_ceiling', []).append(
            one_step_r2(g0t, g1t, dstd[meta[:, 0] == c].unsqueeze(-1)))

    # 变体选择（预注册口径）：候选 {A,B,C,D} 在验证配置（32-39）上的响应 R²，
    # 每 seed 取 argmax 为最佳变体；held-out 只报最佳变体的 ΔR²。
    val_r2 = {}
    for c in val:
        te = dstd[meta[:, 0] == c].unsqueeze(-1)
        val_r2.setdefault('A_pool', []).append(one_step_r2(G0p, G1p, te))
    for c in val:
        g0b, g1b = predict_B(c)
        val_r2.setdefault('B_lstsq', []).append(
            one_step_r2(g0b, g1b, dstd[meta[:, 0] == c].unsqueeze(-1)))
    for c in val:
        g0c, g1c = predict_C(c)
        val_r2.setdefault('C_ridge_val', []).append(
            one_step_r2(g0c, g1c, dstd[meta[:, 0] == c].unsqueeze(-1)))
    for c in val:
        g0d, g1d = predict_D(c)
        val_r2.setdefault('D_masked', []).append(
            one_step_r2(g0d, g1d, dstd[meta[:, 0] == c].unsqueeze(-1)))
    val_means = {k: float(np.mean(v)) for k, v in val_r2.items()}
    best_variant = max(('A_pool', 'B_lstsq', 'C_ridge_val', 'D_masked'),
                       key=lambda k: val_means[k])
    held_r2_best = float(np.mean(r2[best_variant]))
    held_r2_pool = float(np.mean(r2['A_pool']))

    # 辅判据：边权归一化 MSE（held-out，vs 逐配置真值图）
    mse = {}
    for name, fn in (('A_pool', lambda c: (G0p, G1p)), ('B_lstsq', predict_B),
                     ('C_ridge_val', predict_C), ('D_masked', predict_D)):
        err = tot = 0.0
        for c in held:
            g0m, g1m = fn(c)
            g0t, g1t = graphs[c]
            err += np.sum((g0m - g0t) ** 2) + np.sum((g1m - g1t) ** 2)
            tot += np.sum(g0t ** 2) + np.sum(g1t ** 2)
        mse[name] = float(err / tot)
    # 块召回（held-out 平均，每个变体）
    recall = {}
    for name, fn in (('A_pool', lambda c: (G0p, G1p)), ('B_lstsq', predict_B),
                     ('C_ridge_val', predict_C), ('D_masked', predict_D), ('E_ceiling', graphs.get)):
        rc = []
        for c in held:
            g0m, g1m = fn(c)
            rc.append(pair_recall(g0m, BLOCKS_G0) + pair_recall(g1m, BLOCKS_G1)
                      + pair_recall(g1m, ALSO_G1))
        recall[name] = float(np.mean(rc))
    return dict(seed=seed, r2={k: float(np.mean(v)) for k, v in r2.items()},
                val_r2=val_means, best_variant=best_variant,
                held_delta_r2_best=held_r2_best - held_r2_pool,
                best_lam_C=best_lam, val_r2_by_lam=val_r2_by_lam,
                mse=mse, recall=recall)


def main():
    assert (OUT / 'protocol.json').exists(), 'protocol 必须先预注册'
    if (OUT / 'result.json').exists():
        raise RuntimeError('Refusing overwrite')
    seeds = [1106, 1107, 1108]
    rows = [evaluate_seed(s) for s in seeds]
    out = {}
    for name in ('A_pool', 'B_lstsq', 'C_ridge_val', 'D_masked'):
        vals = [r['r2'][name] for r in rows]
        pool = [r['r2']['A_pool'] for r in rows]
        out[name] = dict(r2_3seed_mean=float(np.mean(vals)),
                         delta_r2_3seed_mean=float(np.mean(np.array(vals) - np.array(pool))))
    ceil = float(np.mean([r['r2']['E_ceiling'] for r in rows]))
    poolm = out['A_pool']['r2_3seed_mean']
    best_delta = float(np.mean([r['held_delta_r2_best'] for r in rows]))
    report = dict(task='1.2 v2 conditioned operator variants + ceiling diagnostic (pre-registered)',
                  protocol='results/w3_conditioned_1p2_v2/protocol.json',
                  seeds=rows, variants=out,
                  ceiling=dict(r2_3seed_mean=ceil,
                               delta_vs_pool=ceil - poolm,
                               structural_unreachable=(ceil - poolm) < 0.3),
                  primary=dict(selection='best variant per seed by validation R2 among {A,B,C,D}',
                               held_delta_r2_best_3seed_mean=best_delta,
                               gate_ge_0p3=best_delta >= 0.3),
                  secondary=dict(
                      mse_ratio=dict(A_pool=1.0,
                                     B_lstsq=float(np.mean([r['mse']['A_pool'] / r['mse']['B_lstsq'] for r in rows])),
                                     C_ridge_val=float(np.mean([r['mse']['A_pool'] / r['mse']['C_ridge_val'] for r in rows])),
                                     D_masked=float(np.mean([r['mse']['A_pool'] / r['mse']['D_masked'] for r in rows]))),
                      recall=dict(**{k: float(np.mean([r['recall'][k] for r in rows])) for k in rows[0]['recall']})),
                  note='E_ceiling is a diagnostic upper bound (per-config true graph), not a method; '
                       'if ceiling-pool < 0.3 the primary gate is structurally unreachable in '
                       'response space for this operator family — evidence for Chief ruling')
    (OUT / 'result.json').write_text(json.dumps(report, indent=2), encoding='utf-8')
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
