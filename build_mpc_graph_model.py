# -*- coding: utf-8 -*-
"""build_mpc_graph_model.py -- 1.4 图信息 MPC 的预测模型构建（离线，只读 E1 结果）

- mpc_g：E1 因果图（control_result.npz 的 G0/G1 + mu/sd，28 通道，积分先验已含）
  反标准化到物理单位，冻结不重拟合；
- mpc_g_refit：同结构掩码（|G|>0.01 边 + 积分骨架位置），在 E1 long_steps Δ
  （物理单位）上最小二乘重拟合——图给结构、数据给系数。
输出：results/mpc_graph_1p4/model_graph.npz
"""
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent
OUT = ROOT / 'results' / 'mpc_graph_1p4'
E2 = ROOT / 'results' / 'causal_yaw90_e2'

STATE = list(range(6, 18))   # pos(6:9) vel(9:12) euler(12:15) rate(15:18)
TORQ = list(range(21, 24))
ROTOR = list(range(24, 28))


def de_standardize(A_r, mu, sd):
    # x_std(t+1) = A_r x_std(t); x_phys = sd*x_std + mu
    # x_phys(t+1) = sd⊙A_r⊙(x_phys(t)−mu)/sd + mu
    # A_phys[i,j] = sd[i]·A_r[i,j]/sd[j]; b_phys[i] = mu[i] − Σ_j A_phys[i,j]·mu[j]
    A_phys = (A_r * sd[:, None]) / sd[None, :]
    b_phys = mu - A_phys @ mu
    return A_phys, b_phys


def main():
    assert (OUT / 'protocol.json').exists(), 'protocol 必须先预注册'
    z = np.load(E2 / 'e1_control' / 'control_result.npz')
    g0, g1, mu, sd = z['g0'], z['g1'], z['mu'], z['sd']
    I = np.eye(28)
    A_r = np.linalg.inv(I - g0) @ g1         # 标准空间一步转移（validate_prior 口径：x(t+1)=U0·G1·x(t)）

    # ---- mpc_g：冻结图（物理单位）----
    A_phys, b_phys = de_standardize(A_r, mu, sd)
    A12 = A_phys[np.ix_(STATE, STATE)]
    B_tau = A_phys[np.ix_(STATE, TORQ)]
    B_col = A_phys[np.ix_(STATE, ROTOR)].mean(axis=1)
    b12 = b_phys[STATE]
    B4 = np.column_stack([B_col, B_tau])       # [collective, tau_x, tau_y, tau_z]
    u_ref = np.array([1.8720059394836426 * 9.81, 0, 0, 0])  # 悬停 trim（质量×g）

    # ---- mpc_g_refit：图结构掩码 + Δ 数据重拟合 ----
    longz = np.load(E2 / 'seed_1106' / 'long_steps.npz')
    post = longz['post']                      # [600, 60, 28] 物理单位
    fact = longz['factual']
    delta = post - fact
    # 回归：Δx(t+1) ≈ A12 Δx(t) + B4 Δu(t)，Δu=[collective−mean, torque] 用记录通道
    Xt, Xt1, Ut = [], [], []
    for n in range(delta.shape[0]):
        d = delta[n]
        for t in range(d.shape[0] - 1):
            Xt.append(d[t, STATE])
            Xt1.append(d[t + 1, STATE])
            u = np.zeros(4)
            u[0] = d[t, ROTOR].mean()
            u[1:] = d[t, TORQ]
            Ut.append(u)
    Xt, Xt1, Ut = map(np.asarray, (Xt, Xt1, Ut))
    # 结构掩码：图边的存在性（|G0|+|G1|>0.01）→ A12 位置；B 掩码全开（输入列物理先验）
    gmask = (np.abs(g0) + np.abs(g1)) > 0.01
    Amask = gmask[np.ix_(STATE, STATE)]
    # 积分骨架位置（图恒有 dt 边）：pos←vel、euler←rate 强制存在
    for i in range(3):
        Amask[6 + i, 3 + i] = True     # vel→pos
        Amask[3 + i, 9 + i] = True     # rate→euler
    n_state, n_in = len(STATE), 4
    # 结构掩码最小二乘：逐行解
    A_refit = np.zeros((n_state, n_state))
    B_refit = np.zeros((n_state, n_in))
    Xall = np.hstack([Xt, Ut])
    for i in range(n_state):
        cols = list(np.flatnonzero(Amask[i])) + [n_state + k for k in range(n_in)]
        coef = np.linalg.lstsq(Xall[:, cols], Xt1[:, i], rcond=None)[0]
        A_refit[i, np.flatnonzero(Amask[i])] = coef[: Amask[i].sum()]
        B_refit[i] = coef[Amask[i].sum():]

    if (OUT / 'model_graph.npz').exists():
        raise RuntimeError('Refusing overwrite')
    np.savez(OUT / 'model_graph.npz',
             A12=A12, B4=B4, b12=b12, u_ref=u_ref,
             A_refit=A_refit, B_refit=B_refit,
             mu=mu, sd=sd, source='e1_control/control_result.npz + seed_1106 long_steps (read-only)')
    meta = dict(state_order='pos3 vel3 euler3 rate3 (deviation from hover)',
                control_order='collective_dev tau_x tau_y tau_z',
                u_ref_N=u_ref.tolist(),
                mask_edge_threshold=0.01,
                graph='A_r=inv(I-G0)@G1 (validate_prior 口径), de-standardized A[i,j]=sd[i]*A_r[i,j]/sd[j]',
                refit='masked least squares on seed_1106 long_steps delta (600x60x28)')
    (OUT / 'model_meta.json').write_text(json.dumps(meta, indent=2), encoding='utf-8')
    print('A12 diag:', np.round(np.diag(A12), 3).tolist())
    print('A_refit diag:', np.round(np.diag(A_refit), 3).tolist())
    print('B4 (collective,tau):', np.round(B4[8:12, :], 4).tolist())
    print('B_refit:', np.round(B_refit[8:12, :], 4).tolist())
    print('DONE')


if __name__ == '__main__':
    main()
