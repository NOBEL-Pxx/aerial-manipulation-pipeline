# -*- coding: utf-8 -*-
"""mpc_graph_1p4.py -- 1.4 图信息整机 MPC 控制器（加性实现，不改 FlightController）

- MpcGraphController(FlightController)：apply() 头部用 osqp 解 LQI-MPC 得
  [collective_dev, tau]，尾部（CoM 读取、分配器、盒约束、wrench 合成、遥测）
  为基类 apply 的逐字副本（audit_apply_tail 采集时 assert），唯一差异是
  基类的「CoM 反矩前馈行」被去掉——MPC 臂不使用默认前馈路径（协议公平性），
  图信息经预测模型进入（图含 CoM→力矩边）。
- 模型：model_graph.npz（A12/B4 冻结图 或 A_refit/B_refit 掩码重拟合），
  悬停 trim 输入 u_ref=[m·g,0,0,0]。
- 状态 17 = [pos3, vel3, euler3, rate3, pos_int3, att_int2]（偏差量）。
"""
import math

import numpy as np
import torch

import __main__ as _main

# 同名别名：由 teleop_m1.py 运行时注入（--mpc-arm 时 import）；离线审计场景无这些名字
try:
    FlightController = _main.FlightController
    ARGS = _main.ARGS
    DT = _main.DT
    q2e = _main.q2e
    e2q = _main.e2q
    qmul = _main.qmul
    world_to_body = _main.world_to_body
    rotation_matrix = _main.rotation_matrix
    GRAVITY = _main.GRAVITY
except AttributeError:
    FlightController = object


class MpcGraphController(FlightController):
    def __init__(self, robot, variant='g'):
        assert variant in ('g', 'refit'), variant
        super().__init__(robot)
        self.mpc_variant = variant
        from pathlib import Path
        import numpy as _np
        z = _np.load(Path(_main.__file__).parent / 'results' / 'mpc_graph_1p4' / 'model_graph.npz')
        if variant == 'g':
            A12, B4 = z['A12'].copy(), z['B4'].copy()
        else:
            A12, B4 = z['A_refit'].copy(), z['B_refit'].copy()
        self.A12, self.B4 = A12, B4
        self.u_ref = z['u_ref'].copy()
        self.pos_int = np.zeros(3)
        self.att_int = np.zeros(2)
        self.solve_ms = []
        self._build_qp()

    # ---------- QP 构造 ----------
    def _build_qp(self):
        import scipy.sparse as sp
        import osqp
        n_x, n_u, N = 17, 4, 15
        Q = np.array([500., 500., 800., 1., 1., 1., 80., 80., 40.,
                      0.5, 0.5, 0.5, 1.5, 1.5, 4., 0.2, 0.2])
        R = np.array([0.02, 0.5, 0.5, 0.5])
        # 增广动力学
        A17 = np.zeros((n_x, n_x))
        A17[:12, :12] = self.A12
        A17[12:15, :3] = DT * np.eye(3)          # pos_int += dt*pos
        A17[15:17, 6:8] = DT * np.eye(2)         # att_int += dt*(roll,pitch)
        A17[12:15, 12:15] = np.eye(3)
        A17[15:17, 15:17] = np.eye(2)
        B17 = np.zeros((n_x, n_u))
        B17[:12, :] = self.B4
        self.A17, self.B17 = A17, B17
        self.n_x, self.n_u, self.N = n_x, n_u, N
        # 变量布局 [x1..xN, u0..u_{N-1}]
        nxv = n_x * N
        nuv = n_u * N
        P = sp.block_diag([sp.kron(sp.eye(N), sp.diags(Q)),
                           sp.kron(sp.eye(N), sp.diags(R))], format='csc')
        q = np.zeros(nxv + nuv)
        # 等式：x_{k+1} = A x_k + B u_k（x0 为常数，进 l/u）
        rows, cols, vals = [], [], []
        l_eq, u_eq = [], []
        for k in range(N):
            for i in range(n_x):
                r = k * n_x + i
                # x_{k+1}[i] 系数 +1
                rows.append(r)
                cols.append(k * n_x + i)
                vals.append(1.0)
                # -A[i,:] x_k；k==0 时 x0 是常数（RHS），不进变量
                if k > 0:
                    for j in range(n_x):
                        rows.append(r)
                        cols.append((k - 1) * n_x + j)
                        vals.append(-A17[i, j])
                # -B[i,:] u_k
                for j in range(n_u):
                    rows.append(r)
                    cols.append(nxv + k * n_u + j)
                    vals.append(-B17[i, j])
                l_eq.append(0.0)
                u_eq.append(0.0)
        Aeq = sp.csc_matrix((vals, (rows, cols)), shape=(nxv, nxv + nuv))
        # 不等式：控制界
        coll_min = self.coll_min - self.u_ref[0]
        coll_max = 30.0 - self.u_ref[0]
        tau_max = 1.5
        lb = np.array([coll_min, -tau_max, -tau_max, -tau_max])
        ub = np.array([coll_max, tau_max, tau_max, tau_max])
        Aineq = sp.csc_matrix(np.zeros((nuv, nxv + nuv)))
        Aineq[:, nxv:] = sp.eye(nuv)
        A = sp.vstack([Aeq, Aineq], format='csc')
        l = np.concatenate([np.array(l_eq), np.tile(lb, N)])
        u = np.concatenate([np.array(u_eq), np.tile(ub, N)])
        self._qp = osqp.OSQP()
        self._qp.setup(P=P, q=q, A=A, l=l, u=u, verbose=False, eps_abs=1e-6,
                       eps_rel=1e-6, max_iter=2000, polish=True)
        self._eq_first_rows = list(range(n_x))
        self._l = l
        self._u = u

    def _solve(self, x0):
        import time
        rhs0 = self.A17 @ x0
        self._l[:self.n_x] = rhs0
        self._u[:self.n_x] = rhs0
        t0 = time.perf_counter()
        self._qp.update(l=self._l, u=self._u)
        res = self._qp.solve()
        self.solve_ms.append((time.perf_counter() - t0) * 1000)
        u = res.x[self.n_x * self.N:][:self.n_u]
        return u

    # ---------- apply：MPC 头 + 基类逐字尾 ----------
    def apply(self) -> tuple[float, float, float]:
        r = self.robot
        pos = r.data.root_pos_w.torch
        quat = r.data.root_quat_w.torch
        velocity = r.data.root_lin_vel_w.torch
        angular = r.data.root_ang_vel_w.torch
        euler = q2e(quat)

        z_error = float(self.ref[2]) - float(pos[0, 2])
        self.pos_int = np.clip(self.pos_int + DT * np.array(
            [float(self.ref[0]) - float(pos[0, 0]),
             float(self.ref[1]) - float(pos[0, 1]), z_error]), -3.0, 3.0)
        self.att_int = np.clip(self.att_int + DT * np.array(
            [float(euler[0, 0]), float(euler[0, 1])]), -3.0, 3.0)

        angular_body = world_to_body(quat, angular)
        raw_angular_body = angular_body.clone()
        if ARGS.rate_filter_hz > 0.0:
            alpha = 1.0 - math.exp(-2.0 * math.pi * ARGS.rate_filter_hz * DT)
            if self.filtered_rate is None:
                self.filtered_rate = angular_body.clone()
            self.filtered_rate += alpha * (angular_body - self.filtered_rate)
            angular_body = self.filtered_rate

        x0 = np.concatenate([
            pos[0].cpu().numpy() - self.ref,
            velocity[0].cpu().numpy(),
            euler[0].cpu().numpy(),
            angular_body[0].cpu().numpy(),
            self.pos_int, self.att_int])
        u = self._solve(x0)
        collective = torch.tensor([float(np.clip(self.u_ref[0] + u[0], self.coll_min, 30.0))],
                                  dtype=torch.float32)
        torque = torch.tensor(u[1:].reshape(1, 3), dtype=torch.float32)
        z_rate_desired = float(np.clip(2.5 * z_error - 0.6 * float(velocity[0, 2]), -1.0, 1.0))

        # ===== 以下为基类 apply 的逐字尾（去 CoM 前馈行，见 audit）=====
        body_mass = r.data.body_mass.torch[0]
        body_com = r.data.body_com_pos_w.torch[0]
        com_world = (body_com * body_mass.unsqueeze(1)).sum(0) / body_mass.sum()
        com_body = (
            rotation_matrix(quat).transpose(1, 2) @ (com_world - pos[0]).view(1, 3, 1)
        ).squeeze(-1)
        force_body = torch.stack((torch.zeros_like(collective), torch.zeros_like(collective), collective), dim=1)
        self.last_velocity_command = (z_rate_desired, 0.0)
        self.last_collective = float(collective[0])
        self.last_com = com_body[0].detach().cpu().numpy().copy()
        delta = (self.allocation_pinv @ torque.T).T
        delta = delta - delta.mean(dim=1, keepdim=True)
        # 2026-11-05 诊断量（定位 scale≈0.62 的静悬饱和来源）
        self.last_torque_norm = float(torque.norm())
        self.last_comxy = float(com_body[0, :2].norm())
        self.last_delta_peak = float(delta.abs().max())
        self.last_yaw = float(euler[0, 2])
        self.last_wz = float(angular_body[0, 2])
        base = collective.unsqueeze(1) / 4.0
        infinity = torch.full_like(delta, float("inf"))
        # This articulation receives a direct wrench, without a motor actuator.
        # Enforce the specified 0.1..10 N design bounds here, before composition.
        positive_scale = torch.where(delta > 1.0e-9, (10.0 - base) / delta, infinity)
        negative_scale = torch.where(delta < -1.0e-9, (base - 0.1) / (-delta), infinity)
        scale = torch.minimum(positive_scale.amin(dim=1), negative_scale.amin(dim=1)).clamp(0.0, 1.0)
        motor = base + scale.unsqueeze(1) * delta
        wrench = (self.allocation @ motor.T).T
        force = torch.stack((torch.zeros_like(wrench[:, 0]), torch.zeros_like(wrench[:, 0]), wrench[:, 0]), dim=1)
        applied_torque = torch.stack((wrench[:, 1], wrench[:, 2], wrench[:, 3]), dim=1)
        r.permanent_wrench_composer.reset()
        r.permanent_wrench_composer.add_forces_and_torques_index(
            forces=force.view(1, 1, 3),
            torques=applied_torque.view(1, 1, 3),
            body_ids=(0,),
            env_ids=self.env0,
            is_global=False,
        )
        self.last_scale = float(scale[0])
        self.saturated = self.last_scale < 0.999
        self.telemetry.append(np.concatenate((
            pos[0].cpu().numpy(), euler[0].cpu().numpy(),
            raw_angular_body[0].cpu().numpy(), torque[0].cpu().numpy(),
            com_body[0].cpu().numpy(), motor[0].cpu().numpy(),
            np.asarray([self.last_scale, self.last_delta_peak]))))
        return float(collective[0]), self.last_scale, float(com_body.norm())


def audit_apply_tail(base_source_path, mpc_source_path) -> bool:
    """审计：MPC apply 的尾部（body_mass 起，去掉 CoM 前馈行）与基类逐节点一致。"""
    import ast
    base_tree = ast.parse(base_source_path.read_text(encoding='utf-8'))
    mpc_tree = ast.parse(mpc_source_path.read_text(encoding='utf-8'))
    base_cls = next(n for n in base_tree.body if isinstance(n, ast.ClassDef) and n.name == 'FlightController')
    base_apply = next(n for n in base_cls.body if isinstance(n, ast.FunctionDef) and n.name == 'apply')
    mpc_cls = next(n for n in mpc_tree.body if isinstance(n, ast.ClassDef) and n.name == 'MpcGraphController')
    mpc_apply = next(n for n in mpc_cls.body if isinstance(n, ast.FunctionDef) and n.name == 'apply')

    def tail_of(fn):
        for i, stmt in enumerate(fn.body):
            if isinstance(stmt, ast.Assign) and any(
                    isinstance(t, ast.Name) and t.id == 'body_mass' for t in stmt.targets):
                return fn.body[i:]
        return None
    base_tail = tail_of(base_apply)
    mpc_tail = tail_of(mpc_apply)
    # 基类尾部去掉 CoM 前馈行（torque = torque + torch.linalg.cross(...)）
    base_filtered = [s for s in base_tail if not (
        isinstance(s, ast.Assign)
        and isinstance(s.value, ast.BinOp) and isinstance(s.value.op, ast.Add)
        and isinstance(s.value.right, ast.Call)
        and isinstance(s.value.right.func, ast.Attribute) and s.value.right.func.attr == 'cross')]
    return ast.dump(ast.Module(body=base_filtered, type_ignores=[]), include_attributes=False) \
        == ast.dump(ast.Module(body=mpc_tail, type_ignores=[]), include_attributes=False)
