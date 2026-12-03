"""0.1 双配置悬停正式验收：五秒悬停门槛，参数化推力模型。

与 flight_static_acceptance.py（冻结 baseline010 门槛）的区别：本模块接受
baseline010 或 unsat_yaw010，记录分配矩阵与源码 SHA，并输出逐门槛 pass/fail。
其余工况完全一致：yaw90 资产、geometry_velocity、物理抓取工况、
causal-calibration-only、主臂 home 位形 q[4]=pi/2、柔顺张手、dt 显式 1/60。
unsat_yaw010 仅诊断体制，不设默认。
"""
from pathlib import Path
import json, hashlib
import numpy as np

DT = 1.0 / 60.0


def run(c):
    import __main__ as m
    assert m.ARGS.tool_tracking == 'geometry_velocity' and m.ARGS.physical_grasp and m.ARGS.causal_calibration_only
    assert m.ARGS.thrust_model in ('baseline010', 'unsat_yaw010'), '0.1 acceptance covers these two configs only'
    p = Path(m.ARGS.causal_output)
    p.mkdir(parents=True, exist_ok=True)
    if (p / 'static.json').exists():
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
        return np.r_[flight.last_scale, flight.last_delta_peak, rate,
                     robot.data.root_pos_w.torch[0].numpy(), flight.telemetry[-1][15:19]]
    for _ in range(480):
        tick()
    rows = np.array([tick() for _ in range(300)])
    root = Path(__file__).resolve().parent
    source_sha = {name: hashlib.sha256((root / name).read_bytes()).hexdigest()
                  for name in ['teleop_m1.py', 'flight_static_acceptance_multi.py', 'thrust_models.py']}
    model = flight.thrust_model
    gates = dict(scale_min=float(rows[:, 0].min()),
                 raw_body_wz_peak_rad_s=float(abs(rows[:, 4]).max()),
                 delta_peak_N=float(rows[:, 1].max()))
    r = dict(task='0.1 hover acceptance', seed=m.ARGS.causal_seed, context=q.tolist(),
             height=float(flight.ref[2]), measurement_seconds=5, settle_seconds=8, dt=DT,
             hover_controller=m.ARGS.hover_controller,
             thrust_model=model['name'], allocation=model['allocation'].tolist(),
             gates=gates,
             gate_pass=dict(scale_min=gates['scale_min'] >= .95,
                            raw_body_wz_peak_rad_s=gates['raw_body_wz_peak_rad_s'] < .02,
                            delta_peak_N=gates['delta_peak_N'] < 3),
             height_error_peak_mm=float(abs(rows[:, 7] - flight.ref[2]).max() * 1000),
             motor_min_N=float(rows[:, 8:].min()), motor_max_N=float(rows[:, 8:].max()),
             contact=False, asset_sha256=hashlib.sha256(Path(m.FOLLOWER_ASSET).read_bytes()).hexdigest(),
             source_sha256=source_sha,
             note=('unsat_yaw010 为诊断体制，不设默认' if model['name'] == 'unsat_yaw010'
                   else 'default control stack'))
    r['pass'] = all(r['gate_pass'].values())
    np.savez(p / 'static.npz', data=rows)
    (p / 'static.json').write_text(json.dumps(r, indent=2), encoding='utf-8')
    m.log('0.1 static acceptance ' + json.dumps(r))
