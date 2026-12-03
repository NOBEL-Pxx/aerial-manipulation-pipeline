# -*- coding: utf-8 -*-
"""mpc_gui_1p4.py -- 1.4 MPC 验收的 GUI 外壳（只做展示，不改判据/不改结果目录）

与 mpc_accept_1p4.py 同一测量（480 稳态 + 300 测量、同 seed/同场景），区别：
- 在非 headless（有视口）下运行，测量过程中把 scale/姿态/δpk 写到右侧面板；
- 结果写到独立的 `--mpc-gui-output` 目录（`gui_result.json`），**不写/不覆盖**
  1.4 的验收 result.json；判据代码原样复制、数值不参与签收。
"""
import hashlib
import json
from pathlib import Path

import numpy as np

DT = 1.0 / 60.0


def run(c):
    import __main__ as m
    assert m.ARGS.tool_tracking == 'geometry_velocity' and m.ARGS.physical_grasp and m.ARGS.causal_calibration_only
    assert m.ARGS.thrust_model == 'baseline010'
    assert m.ARGS.mpc_arm in ('baseline', 'g', 'refit'), 'GUI 外壳需要 --mpc-arm'
    p = Path(m.ARGS.mpc_gui_output)
    p.mkdir(parents=True, exist_ok=True)
    if (p / 'gui_result.json').exists():
        raise RuntimeError('Refusing overwrite: ' + str(p / 'gui_result.json'))
    rng = np.random.default_rng(m.ARGS.causal_seed)
    q = c['leader_home'].copy()
    q[4] = np.pi / 2
    q[:5] += rng.uniform(-.003, .003, 5)
    flight = c['flight']
    robot = c['follower']
    c['gripper_channel'].g = 1.
    flight.ref[:] = [0, 0, float(rng.uniform(1.25, 1.4))]
    flight.ref_velocity[:] = 0.
    status = c.get('status_label')

    def tick():
        c['set_leader_target'](q)
        c['physics_step'](c['source_sample'](q))
        rate = m.world_to_body(robot.data.root_quat_w.torch,
                               robot.data.root_ang_vel_w.torch)[0].numpy()
        row = flight.telemetry[-1]
        return np.r_[flight.last_scale, flight.last_delta_peak, rate,
                     robot.data.root_pos_w.torch[0].numpy(), row[3:6]]

    m.log('1.4 GUI [%s] seed=%d：480 步稳态 → 300 步测量（视口观察倾覆 vs 稳定）'
          % (m.ARGS.mpc_arm, m.ARGS.causal_seed))
    for i in range(480):
        tick()
        if status is not None and i % 60 == 0:
            status.text = '1.4 GUI [%s] settle %d/480' % (m.ARGS.mpc_arm, i)
    rows = []
    for i in range(300):
        rows.append(tick())
        if status is not None and i % 30 == 0:
            e = rows[-1]
            status.text = ('1.4 GUI [%s] %d/300 | scale %.3f | att %.1f deg | dpk %.2f N'
                           % (m.ARGS.mpc_arm, i, e[0],
                              float(np.linalg.norm(e[8:10])) * 180 / np.pi, e[1]))
    rows = np.array(rows)
    result = dict(task='1.4 graph-informed MPC GUI shell (display only; not acceptance evidence)',
                  arm=m.ARGS.mpc_arm, seed=m.ARGS.causal_seed,
                  context=q.tolist(), height=float(flight.ref[2]), dt=DT,
                  settle_steps=480, measure_steps=300,
                  scale_min=float(rows[:, 0].min()),
                  delta_peak_N=float(rows[:, 1].max()),
                  wz_peak_rad_s=float(abs(rows[:, 4]).max()),
                  height_error_peak_mm=float(abs(rows[:, 7] - flight.ref[2]).max() * 1000),
                  attitude_peak_deg=float(np.max(np.linalg.norm(rows[:, 8:10], axis=1)) * 180 / np.pi),
                  display_only=True,
                  note='与 mpc_accept_1p4.run 同测量；判据与签收仍以 results/mpc_graph_1p4 为准')
    np.savez(p / 'static.npz', data=rows)
    (p / 'gui_result.json').write_text(json.dumps(result, indent=2), encoding='utf-8')
    m.log('1.4 GUI [%s] %s' % (m.ARGS.mpc_arm, json.dumps(result)))
