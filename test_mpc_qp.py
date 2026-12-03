# -*- coding: utf-8 -*-
"""test_mpc_qp.py -- 离线 QP 正确性检验：x0=0 → u≈0；并对冻结模型做开环前向推演"""
import sys
import numpy as np
from pathlib import Path

ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
sys.path.insert(0, str(ROOT))

z = np.load(ROOT / 'results' / 'mpc_graph_1p4' / 'model_graph.npz')
A12, B4 = z['A12'], z['B4']
A_refit, B_refit = z['A_refit'], z['B_refit']
u_ref = z['u_ref']

# 手动复刻 QP 结构（同 mpc_graph_1p4.py 的 _build_qp），构造后检验
import scipy.sparse as sp
import osqp

n_x, n_u, N = 17, 4, 15
Q = np.array([500., 500., 800., 1., 1., 1., 80., 80., 40.,
              0.5, 0.5, 0.5, 1.5, 1.5, 4., 0.2, 0.2])
R = np.array([0.02, 0.5, 0.5, 0.5])


def build(A12u, B4u):
    A17 = np.zeros((n_x, n_x))
    A17[:12, :12] = A12u
    A17[12:15, :3] = (1 / 60) * np.eye(3)
    A17[15:17, 6:8] = (1 / 60) * np.eye(2)
    A17[12:15, 12:15] = np.eye(3)
    A17[15:17, 15:17] = np.eye(2)
    B17 = np.zeros((n_x, n_u))
    B17[:12, :] = B4u
    nxv, nuv = n_x * N, n_u * N
    P = sp.block_diag([sp.kron(sp.eye(N), sp.diags(Q)), sp.kron(sp.eye(N), sp.diags(R))], format='csc')
    q = np.zeros(nxv + nuv)
    rows, cols, vals = [], [], []
    l_eq, u_eq = [], []
    for k in range(N):
        for i in range(n_x):
            r = k * n_x + i
            rows.append(r); cols.append(k * n_x + i); vals.append(1.0)
            if k > 0:
                for j in range(n_x):
                    rows.append(r); cols.append((k - 1) * n_x + j); vals.append(-A17[i, j])
            for j in range(n_u):
                rows.append(r); cols.append(nxv + k * n_u + j); vals.append(-B17[i, j])
            l_eq.append(0.0); u_eq.append(0.0)
    Aeq = sp.csc_matrix((vals, (rows, cols)), shape=(nxv, nxv + nuv))
    coll_min = 0.7 * u_ref[0] / 9.81 * 9.81 - u_ref[0]
    lb = np.array([coll_min, -1.5, -1.5, -1.5])
    ub = np.array([30.0 - u_ref[0], 1.5, 1.5, 1.5])
    Aineq = sp.csc_matrix(np.zeros((nuv, nxv + nuv)))
    Aineq[:, nxv:] = sp.eye(nuv)
    A = sp.vstack([Aeq, Aineq], format='csc')
    l = np.concatenate([np.array(l_eq), np.tile(lb, N)])
    u = np.concatenate([np.array(u_eq), np.tile(ub, N)])
    qp = osqp.OSQP()
    qp.setup(P=P, q=q, A=A, l=l, u=u, verbose=False, eps_abs=1e-6, eps_rel=1e-6, max_iter=2000, polish=True)
    return qp, A17, l, u


def solve(qp, l, u, x0, A17):
    rhs = A17 @ x0
    l[:n_x] = rhs
    u[:n_x] = rhs
    qp.update(l=l, u=u)
    res = qp.solve()
    return res.x[n_x * N:][:n_u]


for name, A12u, B4u in (('g', A12, B4), ('refit', A_refit, B_refit)):
    qp, A17, l, u = build(A12u, B4u)
    u0 = solve(qp, l, u, np.zeros(n_x), A17)
    print('%s: x0=0 -> u = %s (应≈0)' % (name, np.round(u0, 6)))
    # 前向推演：初始 5° 滚转 + 模型自身动力学（无 MPC），看模型是否预测稳定
    x = np.zeros(n_x)
    x[6] = np.deg2rad(5.0)
    trace = []
    A = A17[:12, :12]
    for _ in range(60):
        x[:12] = A @ x[:12]
        x[12:15] += (1 / 60) * x[:3]
        x[15:17] += (1 / 60) * x[6:8]
        trace.append(float(np.degrees(abs(x[6]))))
    print('%s: 5°初始滚转无控前向 60 步: 末态 roll=%.3f°（模型是否自稳？）' % (name, trace[-1]))
