# -*- coding: utf-8 -*-
"""w5_domain_collect.py -- 0.4 W5 域随机化语料：扰动注入 + E1 式语料采集

加性实现：不改 FlightController 类。三类扰动：
- payload：载荷质量加到 base_link（body 0），在 FlightController 创建前写入
  （teleop_m1.py 主流程调用 apply_payload），控制器质量估计与物理一致；
- actuator：执行器效能增益 = 名义电机力 × gain，wrap flight.apply 后补 wrench
  差分 dw=A@((gain-1)·motor)（health 语料同款注入，label 而已）；
- wind：二次阻力模型 F=0.5·rho·Cd·A·v² 水平施加于 base_link 质心（全局系，
  is_global=True）；rho=1.225，A 取资产 base_link 包围盒迎风面积，Cd=1.0
  （钝体标称）；标定运行验证每档风速下稳态推力倾角与阻力模型一致。

语料采集复用 causal_e1_collect.run（E1 同协议：28 通道、8 步短窗、60 步长窗、
±dose、签名干预），扰动层先 wrap 在 flight.apply 上，干预在扰动之上叠加。
"""
import json
import hashlib
import math
from pathlib import Path

import numpy as np
import torch

RHO = 1.225
CD_NOMINAL = 1.0


def apply_payload(follower, payload_g):
    """载荷质量加到 base_link（body 0）。返回 (旧质量kg, 新质量kg)。"""
    if payload_g <= 0:
        return None
    masses = follower.data.body_mass.torch[0].clone()
    old = float(masses[0])
    masses[0] = old + payload_g / 1000.0
    follower.set_masses_index(masses=masses.unsqueeze(0), body_ids=None, env_ids=None, full_data=True)
    return dict(old_base_kg=old, new_base_kg=float(masses[0]), payload_g=payload_g)


def frontal_area(simulation, follower_prim_path):
    """base_link 包围盒迎风面积（沿 +X 风速方向的 yz 投影），来自 USD 几何。"""
    from pxr import UsdGeom
    prim = simulation.stage.GetPrimAtPath(follower_prim_path + '/base_link')
    bbox = UsdGeom.BBoxCache(0.0, [UsdGeom.Tokens.default_]).ComputeWorldBound(prim)
    rng = bbox.ComputeAlignedRange()
    size = rng.GetSize()
    return float(size[1] * size[2])


def install(c, actuator_gain, wind_mps):
    """wrap flight.apply：actuator gain + wind drag。返回报告 dict。"""
    import __main__ as m
    flight = c['flight']
    robot = c['follower']
    A = flight.allocation.numpy()
    report = dict(actuator_gain=actuator_gain, wind_mps=wind_mps)
    if actuator_gain == 1.0 and wind_mps == 0.0:
        return report
    if wind_mps > 0:
        area = frontal_area(c['simulation'], '/World/envs/env_0/Follower')
        report['drag'] = dict(rho=RHO, cd=CD_NOMINAL, frontal_area_m2=area,
                              force_at_2mps_N=0.5 * RHO * CD_NOMINAL * area * 4.0,
                              note='wind speed is model input; force is model output (quadratic drag)')
    original_apply = flight.apply

    def wrapped_apply():
        result = original_apply()
        nominal = flight.telemetry[-1][15:19].copy()
        if actuator_gain != 1.0:
            effective = nominal * actuator_gain
            dw = A @ (effective - nominal)
            if abs(dw).max() > 1e-12:
                # dw 是体轴系力矩（A 为体轴分配矩阵），与 health 语料同口径 is_global=False
                robot.permanent_wrench_composer.add_forces_and_torques_index(
                    forces=torch.zeros(1, 1, 3, dtype=torch.float32),
                    torques=torch.tensor(dw[1:].reshape(1, 1, 3), dtype=torch.float32),
                    body_ids=(0,), env_ids=flight.env0, is_global=False)
        if wind_mps > 0:
            vx = float(robot.data.root_lin_vel_w.torch[0, 0])
            v_rel = wind_mps - vx
            drag = 0.5 * RHO * CD_NOMINAL * report['drag']['frontal_area_m2'] * v_rel * abs(v_rel)
            # 风阻力是世界系水平力（is_global=True）
            robot.permanent_wrench_composer.add_forces_and_torques_index(
                forces=torch.tensor([[[drag, 0.0, 0.0]]], dtype=torch.float32),
                torques=torch.zeros(1, 1, 3, dtype=torch.float32),
                body_ids=(0,), env_ids=flight.env0, is_global=True)
        return result

    flight.apply = wrapped_apply
    return report


def run(c):
    """--w5-domain 主入口：注入扰动 + 复用 causal_e1_collect 采集。"""
    import __main__ as m
    assert m.ARGS.thrust_model == 'baseline010'
    assert m.ARGS.tool_tracking == 'geometry_velocity' and m.ARGS.physical_grasp and m.ARGS.causal_calibration_only
    out = Path(m.ARGS.causal_output)
    out.mkdir(parents=True, exist_ok=True)
    if (out / 'q_corpus.pt').exists():
        raise RuntimeError('Refusing overwrite')
    report = install(c, m.ARGS.w5_actuator_gain, m.ARGS.w5_wind_mps)
    report['payload'] = dict(payload_g=m.ARGS.w5_payload_g)
    from causal_e1_collect import run as e1_run
    e1_run(c)
    root = Path(__file__).resolve().parent
    report.update(dict(
        source_sha256={name: hashlib.sha256((root / name).read_bytes()).hexdigest()
                       for name in ['teleop_m1.py', 'w5_domain_collect.py', 'causal_e1_collect.py',
                                    'thrust_models.py', 'hover_ctrl_v2.py']},
        asset_sha256=hashlib.sha256(Path(m.FOLLOWER_ASSET).read_bytes()).hexdigest(),
        seed=m.ARGS.causal_seed, configs=m.ARGS.causal_configs,
        dose=m.ARGS.causal_dose, signed=m.ARGS.causal_signed))
    (out / 'w5_schema.json').write_text(json.dumps(report, indent=2), encoding='utf-8')


def run_wind_calibration(c):
    """--w5-wind-calibration：每档风速 10s 稳态，验证 F≈m·g·tan(θ)。"""
    import __main__ as m
    out = Path(m.ARGS.causal_output)
    out.mkdir(parents=True, exist_ok=True)
    if (out / 'calibration.json').exists():
        raise RuntimeError('Refusing overwrite')
    flight = c['flight']
    robot = c['follower']
    rng = np.random.default_rng(m.ARGS.causal_seed)
    q = c['leader_home'].copy()
    q[4] = np.pi / 2
    q[:5] += rng.uniform(-.003, .003, 5)
    c['gripper_channel'].g = 1.
    flight.ref[:] = [0, 0, float(rng.uniform(1.25, 1.4))]
    flight.ref_velocity[:] = 0.
    area = frontal_area(c['simulation'], '/World/envs/env_0/Follower')
    mass = float(np.asarray(robot.root_view.get_masses().numpy()).sum())
    speeds = [0.0, 0.5, 1.0, 1.5, 2.0]
    rows = []
    original_apply = flight.apply

    def tick():
        c['set_leader_target'](q)
        c['physics_step'](c['source_sample'](q))
        return np.r_[robot.data.root_pos_w.torch[0].numpy(), m.q2e(robot.data.root_quat_w.torch)[0].numpy()]

    for _ in range(480):
        tick()
    for v in speeds:
        def wrapped():
            result = original_apply()
            if v > 0:
                vx = float(robot.data.root_lin_vel_w.torch[0, 0])
                v_rel = v - vx
                drag = 0.5 * RHO * CD_NOMINAL * area * v_rel * abs(v_rel)
                robot.permanent_wrench_composer.add_forces_and_torques_index(
                    forces=torch.tensor([[[drag, 0.0, 0.0]]], dtype=torch.float32),
                    torques=torch.zeros(1, 1, 3, dtype=torch.float32),
                    body_ids=(0,), env_ids=flight.env0, is_global=True)
            return result
        flight.apply = wrapped
        for _ in range(120):
            tick()
        meas = np.array([tick() for _ in range(300)])
        flight.apply = original_apply
        for _ in range(120):
            tick()
        tilt = float(np.linalg.norm(meas[:, 3:5].mean(0)))
        f_model = 0.5 * RHO * CD_NOMINAL * area * v * abs(v)
        f_balance = mass * 9.81 * math.tan(tilt)
        rows.append(dict(wind_mps=v, drag_model_force_N=f_model,
                         steady_tilt_rad=tilt, balanced_force_N=f_balance,
                         consistency_ratio=(f_balance / f_model) if f_model > 1e-9 else None,
                         x_drift_m=float(abs(meas[:, 0].mean() - flight.ref[0]))))
    r = dict(procedure='wind drag model verification: steady tilt vs F=m·g·tan(θ)',
             rho=RHO, cd=CD_NOMINAL, frontal_area_m2=area, mass_kg=mass,
             speeds=rows, seed=m.ARGS.causal_seed,
             note='force applied is quadratic-drag model output; consistency ratio ~1 means '
                  'the titled-thrust balance confirms the applied force maps to a physical wind speed')
    (out / 'calibration.json').write_text(json.dumps(r, indent=2), encoding='utf-8')
    m.log('W5 wind calibration ' + json.dumps(r))
