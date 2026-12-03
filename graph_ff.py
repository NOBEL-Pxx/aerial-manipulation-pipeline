# -*- coding: utf-8 -*-
"""graph_ff.py -- 表 1 图耦合前馈臂（controller 层注入，逐字副本 + AST 审计）

protocol: results/w5_table1_ff/protocol.md
设计纪律（与 com_ff_controller.py 同款）：
- 基类 teleop_m1.FlightController **完全不动**；本模块 apply 是基类 apply 的逐字副本，
  唯一差异是 CoM 反矩前馈的**来源**：
    基类：torque += cross(com_body, F)        （逐帧实测 CoM）
    本类：torque += cross(com_pred, F)        （图预测 CoM：上电标定 + G1 joint→com 边）
  注入点在 `delta = allocation_pinv @ torque` **之前**，经过分配器/饱和，不绕过控制回路。
- 内置 AST 审计 audit_apply_verbatim()：把本类 apply 的差异语句换回基类语句后，
  AST 必须与基类逐节点一致；基类漂移会 assert，防止副本悄悄过时。
- 一次性标定：com(0), q(0) 在 rebase()/首帧记录；此后 com_pred = com(0) + w·(q−q(0))。
"""
import ast
import math

import numpy as np
import torch

import __main__ as _main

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

BASE_COM_LINE = "torque = torque + torch.linalg.cross(com_body, force_body, dim=-1)"


class GraphFfController(FlightController):
    """图耦合 CoM 前馈臂：apply 与基类逐字相同，只替换 CoM 前馈来源。"""

    def __init__(self, robot, edges_path, joint_ids, gain=1.0):
        super().__init__(robot)
        z = np.load(edges_path)
        G1 = z["G1"]
        sd_j = z["sd_joint"]
        sd_com = z["sd_com"]
        w = G1[np.ix_(range(6), [18, 19, 20])] * (sd_com[None, :] / sd_j[:, None])
        self._graph_w = torch.tensor(w * float(gain), dtype=torch.float32)
        self._joint_ids = list(joint_ids)[:6]
        self._q0 = None
        self._com0 = None
        self.last_uff = None
        self.uff_norm = 0.0
        self.uff_frames = 0

    def rebase(self):
        """任务起点重锚定：下一次 apply 重新记录 q0/com0。"""
        self._q0 = None
        self._com0 = None

    def _graph_com_body(self, com_body: torch.Tensor) -> torch.Tensor:
        q = self.robot.data.joint_pos.torch[0, self._joint_ids]
        if self._q0 is None:
            self._q0 = q.clone()
            self._com0 = com_body.clone()
        delta = q - self._q0
        pred = self._com0 + (delta @ self._graph_w).unsqueeze(0)   # (1,3)，与 com_body 同形
        self.last_uff = pred.detach().cpu().numpy().copy()
        one = torch.tensor([[0.0, 0.0, 1.0]], dtype=pred.dtype)
        self.uff_norm = float(torch.linalg.cross(pred, one, dim=-1).norm())
        self.uff_frames += 1
        if self.uff_frames % 120 == 0:
            _main.log("graph_ff frame=%d com_pred=%s dq_max=%.4f"
                      % (self.uff_frames, np.round(self.last_uff, 5).tolist(),
                         float(delta.abs().max())))
        return pred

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
        # 与基类的唯一差异：CoM 反矩前馈的来源 = 图预测（上电标定 + G1 joint→com 外推）
        torque = torque + torch.linalg.cross(self._graph_com_body(com_body), force_body, dim=-1)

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


class _RestoreBaseComLine(ast.NodeTransformer):
    """把本类 apply 的图 CoM 语句换回基类语句（torque += cross(com_body, F)）。"""

    def visit_Assign(self, n):
        dump = ast.dump(n.value)
        if "_graph_com_body" in dump:
            return ast.parse(BASE_COM_LINE).body[0]
        return self.generic_visit(n)


def audit_apply_verbatim(base_source_path, subclass_source_path) -> bool:
    base_tree = ast.parse(base_source_path.read_text(encoding="utf-8"))
    sub_tree = ast.parse(subclass_source_path.read_text(encoding="utf-8"))
    base_cls = next(n for n in base_tree.body if isinstance(n, ast.ClassDef)
                    and n.name == "FlightController")
    base_apply = next(n for n in base_cls.body if isinstance(n, ast.FunctionDef)
                      and n.name == "apply")
    sub_cls = next(n for n in sub_tree.body if isinstance(n, ast.ClassDef)
                   and n.name == "GraphFfController")
    sub_apply = next(n for n in sub_cls.body if isinstance(n, ast.FunctionDef)
                     and n.name == "apply")
    restored = _RestoreBaseComLine().visit(sub_apply)
    base_dump = ast.dump(ast.Module(body=base_apply.body, type_ignores=[]),
                         include_attributes=False)
    restored_dump = ast.dump(ast.Module(body=restored.body, type_ignores=[]),
                             include_attributes=False)
    return base_dump == restored_dump
