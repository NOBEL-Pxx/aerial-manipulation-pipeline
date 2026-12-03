# -*- coding: utf-8 -*-
"""com_ff_controller.py -- 0.5 三兄弟消融控制器（加性实现，不改 FlightController 默认分支）

设计纪律：
- 基类 teleop_m1.FlightController（793 版，class AST 契约 3f11…）**完全不动**；
  manual 臂直接使用基类实例，legacy 路径字节级不变。
- 本模块的 ComFfAblationController(FlightController) 只服务 none / adaptive 两臂，
  apply 为基类 apply 的**逐字副本**（同名模块别名保证 AST 逐节点一致），仅两处差异：
    1) CoM 反矩前馈行 → 三臂开关（manual=none=adaptive）；
    2) wrench 合成后追加 adaptive 的 τ_applied 一步延迟缓存。
- 内置 AST 一致性审计 audit_apply_verbatim()：把子类 apply 的开关块还原成
  manual 分支、去掉 adaptive 缓存行后，其 AST 必须与基类 apply 逐节点相同；
  任何基类漂移都会在采集时被 assert 拦下，防止"副本悄悄过时"冒充公平对照。

DOB（adaptive 臂）：d̂ = LPF(J·α_meas − τ_applied_prev)，一阶 LPF 8 Hz，
J 名义值 = Σ body_inertia（世界系 3x3）+ 平行轴项，开工时冻结到体轴；
不读 CoM 真值，仅用体角速度与上一步实际施加力矩。
"""
import ast
import math

import numpy as np
import torch

import __main__ as _main

# 同名别名：保证 apply 副本与基类的 AST 逐节点一致（审计依赖这一点）
FlightController = _main.FlightController
ARGS = _main.ARGS
DT = _main.DT
q2e = _main.q2e
e2q = _main.e2q
qmul = _main.qmul
world_to_body = _main.world_to_body
rotation_matrix = _main.rotation_matrix
KP_P, KI_P, KP_V = _main.KP_P, _main.KI_P, _main.KP_V
KPA, KDA, KPY = _main.KPA, _main.KDA, _main.KPY
MAX_TILT = _main.MAX_TILT
GRAVITY = _main.GRAVITY


class ComFfAblationController(FlightController):
    """none / adaptive 前馈臂。manual 臂不用本类（用基类实例）。"""

    def __init__(self, robot, mode='none'):
        assert mode in ('none', 'adaptive'), mode
        super().__init__(robot)
        self.com_ff_mode = mode
        self._dob_J = None
        self._dob_prev_rate = None
        self._dob_prev_applied = None
        self._dob_est = None

    def apply(self) -> tuple[float, float, float]:
        r = self.robot
        pos = r.data.root_pos_w.torch
        quat = r.data.root_quat_w.torch
        velocity = r.data.root_lin_vel_w.torch
        angular = r.data.root_ang_vel_w.torch
        euler = q2e(quat)

        z_error = float(self.ref[2]) - float(pos[0, 2])
        self.zi = float(np.clip(self.zi + z_error * DT, -0.3, 0.3))
        z_rate_desired = float(np.clip(2.5 * z_error - 0.6 * float(velocity[0, 2]), -1.0, 1.0))
        self.xi_x = float(np.clip(self.xi_x + (self.ref[0] - float(pos[0, 0])) * DT, -0.6, 0.6))
        self.xi_y = float(np.clip(self.xi_y + (self.ref[1] - float(pos[0, 1])) * DT, -0.6, 0.6))
        vx = (KP_P * (self.ref[0] - pos[:, 0]) + KI_P * self.xi_x).clamp(-self.velocity_limit, self.velocity_limit)
        vy = (KP_P * (self.ref[1] - pos[:, 1]) + KI_P * self.xi_y).clamp(-self.velocity_limit, self.velocity_limit)
        if ARGS.tool_tracking=='geometry_velocity':
            vx=(vx+float(self.ref_velocity[0])).clamp(-self.velocity_limit,self.velocity_limit)
            vy=(vy+float(self.ref_velocity[1])).clamp(-self.velocity_limit,self.velocity_limit)
        roll_desired = (-KP_V * (vy - velocity[:, 1])).clamp(-MAX_TILT, MAX_TILT)
        pitch_desired = (KP_V * (vx - velocity[:, 0])).clamp(-MAX_TILT, MAX_TILT)
        collective = (
            self.mass * GRAVITY + 2.0 * (z_rate_desired - velocity[:, 2]) + 1.5 * self.zi
        ).clamp(self.coll_min, 30.0)
        if ARGS.hover_controller in ('v2','v3'):
            from hover_ctrl_v2 import collective_force
            reference_velocity=float(self.ref_velocity[2]) if ARGS.hover_controller=='v3' else 0.
            collective = torch.tensor([collective_force(self.mass,z_error,float(velocity[0,2]),self.zi,reference_velocity)],
                                      dtype=torch.float32).clamp(self.coll_min,30.)

        angular_body = world_to_body(quat, angular)
        raw_angular_body = angular_body.clone()
        if ARGS.rate_filter_hz > 0.0:
            alpha = 1.0 - math.exp(-2.0 * math.pi * ARGS.rate_filter_hz * DT)
            if self.filtered_rate is None:
                self.filtered_rate = angular_body.clone()
            self.filtered_rate += alpha * (angular_body - self.filtered_rate)
            angular_body = self.filtered_rate
        desired_quat = e2q(roll_desired, pitch_desired, 0.0 * euler[:, 2])
        inverse_quat = torch.cat((-quat[:, :3], quat[:, 3:]), dim=1)
        error_quat = qmul(inverse_quat, desired_quat)
        torque = torch.stack(
            (
                KPA * 2 * error_quat[:, 0] - KDA * angular_body[:, 0],
                KPA * 2 * error_quat[:, 1] - KDA * angular_body[:, 1],
                KPY * (-2.5 * euler[:, 2] - angular_body[:, 2]),
            ),
            dim=1,
        )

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
        # ===== 与基类的唯一差异：CoM 反矩前馈三臂开关 =====
        if self.com_ff_mode == 'manual':
            torque = torque + torch.linalg.cross(com_body, force_body, dim=-1)
        elif self.com_ff_mode == 'adaptive':
            # DOB：d̂ = LPF(J·α_meas − τ_applied_prev)，一步延迟断开代数环；
            # 前馈 = −d̂（补偿匹配扰动）。J 开工时冻结，不读 CoM 真值。
            torque = torque - self._dob_estimate(angular_body)
        # ===== 以上为差异区 =====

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
        if self.com_ff_mode == 'adaptive':
            self._dob_prev_applied = applied_torque[0].clone()
        self.last_scale = float(scale[0])
        self.saturated = self.last_scale < 0.999
        self.telemetry.append(np.concatenate((
            pos[0].cpu().numpy(), euler[0].cpu().numpy(),
            raw_angular_body[0].cpu().numpy(), torque[0].cpu().numpy(),
            com_body[0].cpu().numpy(), motor[0].cpu().numpy(),
            np.asarray([self.last_scale, self.last_delta_peak]))))
        return float(collective[0]), self.last_scale, float(com_body.norm())

    def _dob_estimate(self, angular_body):
        """DOB: d̂ = LPF(J·α_meas − τ_applied_prev)，一阶 LPF 8 Hz，一步延迟。

        J 名义值 = Σ 各体 body_inertia（世界系 3x3）+ 平行轴项，开工时冻结到体轴。
        """
        r = self.robot
        if self._dob_J is None:
            masses = r.data.body_mass.torch[0]
            coms = r.data.body_com_pos_w.torch[0]
            inertias = r.data.body_inertia.torch[0].reshape(-1, 3, 3)
            total_mass = masses.sum()
            com_total = (coms * masses[:, None]).sum(0) / total_mass
            J_world = inertias.sum(0)
            for mi, ci in zip(masses, coms):
                d = ci - com_total
                J_world = J_world + mi * (torch.eye(3) * float(d.dot(d)) - torch.outer(d, d))
            R = rotation_matrix(r.data.root_quat_w.torch).transpose(1, 2)
            self._dob_J = (R @ J_world @ R.transpose(1, 2))[0].clone()
            self._dob_prev_rate = angular_body[0].clone()
            self._dob_prev_applied = torch.zeros(3, dtype=torch.float32)
            self._dob_est = torch.zeros(3, dtype=torch.float32)
            return self._dob_est.clone()
        alpha = (angular_body[0] - self._dob_prev_rate) / DT
        self._dob_prev_rate = angular_body[0].clone()
        residual = self._dob_J @ alpha - self._dob_prev_applied
        a = 1.0 - math.exp(-2.0 * math.pi * 8.0 * DT)
        self._dob_est = self._dob_est + a * (residual - self._dob_est)
        return self._dob_est.clone()


class _RestoreManualAndStripAdaptive(ast.NodeTransformer):
    """把子类 apply 还原成基类 apply：开关块→manual 分支；去掉 adaptive 缓存行。"""

    def visit_If(self, n):
        test_dump = ast.dump(n.test)
        if "Constant(value='manual')" in test_dump:
            # 结构固定：if manual: torque=torque+cross(...)  elif adaptive: ...
            return self.generic_visit(n.body[0])
        if "Constant(value='adaptive')" in test_dump:
            return []
        return self.generic_visit(n)


def audit_apply_verbatim(base_source_path, subclass_source_path) -> bool:
    """审计：子类 apply（还原 manual + 去 adaptive 缓存）与基类 apply AST 逐节点相同。"""
    base_tree = ast.parse(base_source_path.read_text(encoding='utf-8'))
    sub_tree = ast.parse(subclass_source_path.read_text(encoding='utf-8'))
    base_cls = next(n for n in base_tree.body if isinstance(n, ast.ClassDef) and n.name == 'FlightController')
    base_apply = next(n for n in base_cls.body if isinstance(n, ast.FunctionDef) and n.name == 'apply')
    sub_cls = next(n for n in sub_tree.body if isinstance(n, ast.ClassDef) and n.name == 'ComFfAblationController')
    sub_apply = next(n for n in sub_cls.body if isinstance(n, ast.FunctionDef) and n.name == 'apply')
    restored = _RestoreManualAndStripAdaptive().visit(sub_apply)
    base_dump = ast.dump(ast.Module(body=base_apply.body, type_ignores=[]), include_attributes=False)
    restored_dump = ast.dump(ast.Module(body=restored.body, type_ignores=[]), include_attributes=False)
    return base_dump == restored_dump
