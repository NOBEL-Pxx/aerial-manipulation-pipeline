# -*- coding: utf-8 -*-
"""com_ff_ablation.py -- 0.5 三兄弟消融采集（无/手工/自适应 CoM 前馈）

每 seed 三阶段：480 步稳态 → 300 步静态测量 → 1200 步肩关节正弦动态
（±0.3 rad @ 0.2 Hz，与 hover_arm_test 一致）。指标：静态与动态各记
roll/pitch RMS 与峰值、高度误差峰值、scale_min、delta_peak、wz 峰值、
饱和帧比例。前馈臂由 --com-ff-mode 决定，其余控制参数完全一致。
"""
from pathlib import Path
import json, hashlib
import numpy as np
import math

DT = 1.0 / 60.0


def run(c):
    import __main__ as m
    assert m.ARGS.tool_tracking == 'geometry_velocity' and m.ARGS.physical_grasp and m.ARGS.causal_calibration_only
    assert m.ARGS.thrust_model == 'baseline010'
    assert m.ARGS.com_ff_mode in ('none', 'manual', 'adaptive')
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

    def tick(target):
        c['set_leader_target'](target)
        c['physics_step'](c['source_sample'](target))
        row = flight.telemetry[-1]
        return np.r_[row[3:6], row[6:9], row[19:21], robot.data.root_pos_w.torch[0].numpy()]
    # 返回: euler3, raw_rate3, scale, delta_peak, pos3

    for _ in range(480):
        tick(q)
    rows_static = np.array([tick(q) for _ in range(300)])
    rows_dyn = []
    for i in range(1200):
        target = q.copy()
        target[1] += .3 * math.sin(2 * math.pi * .2 * i * DT)
        rows_dyn.append(tick(target))
    rows_dyn = np.array(rows_dyn)

    def metrics(rows, ref_z):
        euler = rows[:, 0:2]
        rate = rows[:, 2:5]
        scale = rows[:, 5]
        dpk = rows[:, 6]
        pos_z = rows[:, 10]
        return dict(roll_rms_deg=float(np.sqrt(np.mean(euler[:, 0] ** 2)) * 180 / math.pi),
                    pitch_rms_deg=float(np.sqrt(np.mean(euler[:, 1] ** 2)) * 180 / math.pi),
                    attitude_peak_deg=float(np.max(np.linalg.norm(euler, axis=1)) * 180 / math.pi),
                    wz_peak_rad_s=float(abs(rate[:, 2]).max()),
                    scale_min=float(scale.min()),
                    delta_peak_N=float(dpk.max()),
                    saturation_fraction=float((scale < .999).mean()),
                    height_error_peak_mm=float(abs(pos_z - ref_z).max() * 1000))

    root = Path(__file__).resolve().parent
    source_sha = {name: hashlib.sha256((root / name).read_bytes()).hexdigest()
                  for name in ['teleop_m1.py', 'com_ff_ablation.py', 'com_ff_controller.py',
                               'thrust_models.py', 'hover_ctrl_v2.py']}
    from com_ff_controller import audit_apply_verbatim
    verbatim_audit = bool(audit_apply_verbatim(root / 'teleop_m1.py', root / 'com_ff_controller.py'))
    assert verbatim_audit, 'com_ff_controller.apply is not a verbatim copy of FlightController.apply'
    legacy_contract = json.loads((root / 'results' / 'causal_yaw90_e2' / 'model_contract.json').read_text(encoding='utf-8'))
    import ast as _ast, copy as _copy
    controller_node = next(n for n in _ast.parse((root / 'teleop_m1.py').read_text(encoding='utf-8')).body
                           if isinstance(n, _ast.ClassDef) and n.name == 'FlightController')
    class _LegacyOnly(_ast.NodeTransformer):
        def visit_If(self, n):
            if _ast.dump(n.test) == _ast.dump(_ast.parse("ARGS.tool_tracking == 'geometry_velocity'", mode='eval').body):
                return []
            return self.generic_visit(n)
    legacy_ast_sha = hashlib.sha256(_ast.dump(_LegacyOnly().visit(_copy.deepcopy(controller_node)),
                                              include_attributes=False).encode()).hexdigest()
    assert legacy_ast_sha == legacy_contract['controller_ast_sha256'], 'FlightController legacy AST contract broken'
    dob_state = None
    if m.ARGS.com_ff_mode == 'adaptive':
        J = flight._dob_J
        dob_state = dict(J_nominal_body=list(J.detach().cpu().numpy().ravel().astype(float)),
                         lpf_hz=8.0, one_step_delay=True,
                         note='J 由仿真 body_inertia+平行轴定理冻结；不读 CoM 真值')
    r = dict(task='0.5 com-ff three-brothers ablation', mode=m.ARGS.com_ff_mode,
             seed=m.ARGS.causal_seed, context=q.tolist(), height=float(flight.ref[2]),
             dt=DT, settle_steps=480, static_steps=300, dynamic_steps=1200,
             dynamic_excitation='shoulder lift sine +/-0.3 rad @ 0.2 Hz',
             static=metrics(rows_static, flight.ref[2]),
             dynamic=metrics(rows_dyn, flight.ref[2]),
             gates=dict(scale_min=metrics(rows_static, flight.ref[2])['scale_min'],
                        raw_body_wz_peak_rad_s=metrics(rows_static, flight.ref[2])['wz_peak_rad_s'],
                        delta_peak_N=metrics(rows_static, flight.ref[2])['delta_peak_N']),
             dob=dob_state,
             apply_verbatim_audit=verbatim_audit,
             legacy_ast_contract_sha=legacy_contract['controller_ast_sha256'],
             asset_sha256=hashlib.sha256(Path(m.FOLLOWER_ASSET).read_bytes()).hexdigest(),
             source_sha256=source_sha)
    r['gates']['pass'] = (r['gates']['scale_min'] >= .95 and r['gates']['raw_body_wz_peak_rad_s'] < .02
                          and r['gates']['delta_peak_N'] < 3)
    np.savez(p / 'static.npz', data=rows_static)
    np.savez(p / 'dynamic.npz', data=rows_dyn)
    (p / 'result.json').write_text(json.dumps(r, indent=2), encoding='utf-8')
    m.log('0.5 com-ff [%s] seed=%d static roll_rms=%.3fdeg pitch_rms=%.3fdeg | dyn roll_rms=%.3fdeg pitch_rms=%.3fdeg'
          % (r['mode'], r['seed'], r['static']['roll_rms_deg'], r['static']['pitch_rms_deg'],
             r['dynamic']['roll_rms_deg'], r['dynamic']['pitch_rms_deg']))
