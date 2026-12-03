# -*- coding: utf-8 -*-
"""mpc_accept_1p4.py -- 1.4 MPC 验收测量（480 稳态 + 300 测量，0.1 同口径）

三臂共用：baseline（默认 FlightController，前馈开启）、mpc_g、mpc_g_refit。
记录：scale_min / |wz| 峰 / δpk / 高度误差峰 / 姿态误差峰 / MPC 单步求解延迟。
"""
import json
import hashlib
from pathlib import Path

import numpy as np

DT = 1.0 / 60.0


def run(c):
    import __main__ as m
    assert m.ARGS.tool_tracking == 'geometry_velocity' and m.ARGS.physical_grasp and m.ARGS.causal_calibration_only
    assert m.ARGS.thrust_model == 'baseline010'
    assert m.ARGS.mpc_arm in ('baseline', 'g', 'refit')
    p = Path(m.ARGS.causal_output)
    p.mkdir(parents=True, exist_ok=True)
    if (p / 'result.json').exists():
        raise RuntimeError('Refusing overwrite')
    rng = np.random.default_rng(m.ARGS.causal_seed)
    q = c['leader_home'].copy()
    q[4] = np.pi / 2
    q[:5] += rng.uniform(-.003, .003, 5)
    flight = c['flight']
    robot = c['follower']
    c['gripper_channel'].g = 1.
    flight.ref[:] = [0, 0, float(rng.uniform(1.25, 1.4))]
    flight.ref_velocity[:] = 0.

    def tick():
        c['set_leader_target'](q)
        c['physics_step'](c['source_sample'](q))
        rate = m.world_to_body(robot.data.root_quat_w.torch, robot.data.root_ang_vel_w.torch)[0].numpy()
        row = flight.telemetry[-1]
        return np.r_[flight.last_scale, flight.last_delta_peak, rate,
                     robot.data.root_pos_w.torch[0].numpy(), row[3:6]]
    # 返回: scale, dpk, rate3, pos3, euler3

    for _ in range(480):
        tick()
    rows = np.array([tick() for _ in range(300)])
    flight.solve_ms = flight.solve_ms if hasattr(flight, 'solve_ms') else []
    result = dict(task='1.4 graph-informed MPC acceptance', arm=m.ARGS.mpc_arm,
                  seed=m.ARGS.causal_seed, context=q.tolist(), height=float(flight.ref[2]),
                  dt=DT, settle_steps=480, measure_steps=300,
                  scale_min=float(rows[:, 0].min()),
                  delta_peak_N=float(rows[:, 1].max()),
                  wz_peak_rad_s=float(abs(rows[:, 4]).max()),
                  height_error_peak_mm=float(abs(rows[:, 7] - flight.ref[2]).max() * 1000),
                  attitude_peak_deg=float(np.max(np.linalg.norm(rows[:, 8:10], axis=1)) * 180 / np.pi),
                  solve_ms=dict(p50=float(np.percentile(flight.solve_ms, 50)) if flight.solve_ms else None,
                                p99=float(np.percentile(flight.solve_ms, 99)) if flight.solve_ms else None,
                                max=float(np.max(flight.solve_ms)) if flight.solve_ms else None,
                                n=int(len(flight.solve_ms))))
    result['pass'] = (result['scale_min'] >= .95 and result['wz_peak_rad_s'] < .02
                      and result['delta_peak_N'] < 3)
    np.savez(p / 'static.npz', data=rows)
    (p / 'result.json').write_text(json.dumps(result, indent=2), encoding='utf-8')
    m.log('1.4 mpc [%s] seed=%d %s' % (m.ARGS.mpc_arm, m.ARGS.causal_seed, json.dumps(result)))
