# -*- coding: utf-8 -*-
"""grasp_1p7.py -- 1.7 P2 抓取闭环：GRIP_CENTER + 接触力矩解算（协议先行）

在 90° 已验收抓取管线（physical_grasp/yaw90_approach 同源阶段机）上的闭环升级：
- 进场/插入沿用 v1 锚点（固定指内表面 + 半物宽 + 0.005 m 间隙）保证安全插入；
- 闭合阶段新增 GRIP_CENTER 闭环：每 tick 用 FingerMetrology 实测两指内表面
  中点 X（深度 −0.08 m），与物体中心横向偏差 → 有界横向修正（±25 mm/s 风格，
  同 v1 修正限幅），使闭合中点收敛到物体中心；
- 接触力矩解算：τ_c = Σ_sensor (p_s − c_world) × F_s，p_s=传感器原点 pos_w，
  F_s=该传感器 normal+friction 力矩阵净力（手指尺度 ~10 mm，接触点以传感器原点
  近似的力臂误差如实标注）；闭环用途：抬升前双侧接触 + |τ_c|≤0.05 N·m 门；
  抬升/保持期 |τ_c|>0.05 N·m → 中止（非对称夹持）。
- 抬升 120 mm、保持 3 s（180 帧）；滑移中止沿用 v1 SlipCompensator 力帽机制。
"""
import math
import numpy as np
from pathlib import Path

from gripper_metrology import rotation, FingerMetrology


def inner_surfaces(metrology, robot):
    names = list(robot.body_names)
    ids = [names.index('gripper'), names.index('moving_jaw_so101_v1')]
    p = robot.data.body_pos_w.torch[0, ids].cpu().numpy()
    q = robot.data.body_quat_w.torch[0, ids].cpu().numpy()
    rf, rj = rotation(q[0]), rotation(q[1])
    moving = (metrology.geometry['moving_jaw_so101_v1'] @ rj.T + p[1] - p[0]) @ rf
    f = metrology.intersections(metrology.geometry['gripper'], .08)
    m = metrology.intersections(moving, .08)
    if not len(f) or not len(m):
        return None
    return float(f.max()), float(m.min())


def contact_torque(robot, finger_ids, sensors, c_world):
    # 传感器未开 track_pose：传感器坐标系 = 手指 body 坐标系（默认 parent prim 配置），
    # 故传感器原点 = 手指 body 位置；力臂以手指体原点近似（手指尺度 ~10 mm，如实标注）。
    p = robot.data.body_pos_w.torch[0, finger_ids].cpu().numpy()
    tau = np.zeros(3)
    for k, s in enumerate(sensors):
        # 每个 ContactSensor 自身单实例：shape (1, 1, nf, 3) → [0, 0]
        fn = s.data.normal_force_matrix_w.torch[0, 0].cpu().numpy()      # (nf,3)
        ff = s.data.friction_force_matrix_w.torch[0, 0].cpu().numpy()
        F = fn.reshape(-1, 3).sum(axis=0) + ff.reshape(-1, 3).sum(axis=0)
        if np.linalg.norm(F) > 1e-12:
            tau += np.cross(p[k] - c_world, F)
    return tau


def run(c):
    robot, scene, flight = c['follower'], c['scene'], c['flight']
    channel = c['gripper_channel']
    step = c['physics_step']
    sample = c['source_sample']
    import __main__ as main
    DT, ARGS = main.DT, main.ARGS
    log = main.log
    output = Path(ARGS.grasp_output) if ARGS.grasp_output else Path(main.BASE)
    output.mkdir(parents=True, exist_ok=True)
    if (output / 'summary.json').exists():
        raise RuntimeError('Refusing overwrite')
    guard = c.get('force_guard')
    ids = c['follower_ids']
    finger_ids = [list(robot.body_names).index('gripper'),
                  list(robot.body_names).index('moving_jaw_so101_v1')]
    fixed = finger_ids[0]
    payload = scene['payload']
    sensors = [scene['grasp_fixed'], scene['grasp_moving']]
    metrology = FingerMetrology(c['simulation'].stage, '/World/envs/env_0/Follower')
    channel.closed = -.1
    q = c['leader_home'].copy()
    q[4] = math.pi / 2
    from grip_slip_compensation import SlipCompensator
    slip_guard = SlipCompensator(DT)
    active_phase = [0]
    origin_frame = c['frame']
    tau_max = 0.05  # N·m，预注册

    def observe_slip(phase, t):
        pf0 = robot.data.body_pos_w.torch[0, fixed].cpu().numpy()
        rf0 = rotation(robot.data.body_quat_w.torch[0, fixed].cpu().numpy())
        p0 = payload.data.root_pos_w.torch[0].cpu().numpy()
        forces0 = [float(s.data.normal_force_matrix_w.torch.reshape(-1, 3).sum(0).norm())
                   for s in sensors]
        proposed = slip_guard.update((p0 - pf0) @ rf0, rf0, forces0, phase in (3, 4), t)
        if ARGS.grip_adaptive and guard is not None:
            guard.target_force = proposed
    flight.grip_slip_observer = lambda frame: observe_slip(active_phase[0], (frame - origin_frame) * DT)

    rows = []
    torque_rows = []
    last_tau = [np.zeros(3)]
    last_surfaces = [None]

    def tick(phase):
        if c['status_label'] is not None:
            c['status_label'].text = '1.7 grasp | ' + ['Arm setup', 'Slow approach', 'Close / GRIP_CENTER',
                                                       'Lift 120 mm', 'Hold 3 s'][phase]
        c['set_leader_target'](q)
        active_phase[0] = phase
        step(sample(q))
        p = payload.data.root_pos_w.torch[0].cpu().numpy().copy()
        pf = robot.data.body_pos_w.torch[0, fixed].cpu().numpy().copy()
        rf = rotation(robot.data.body_quat_w.torch[0, fixed].cpu().numpy())
        forces = np.array([np.linalg.norm(s.data.normal_force_matrix_w.torch.cpu().numpy()
                                          .reshape(-1, 3).sum(0)) for s in sensors])
        # GRIP_CENTER（实测两指内表面中点）与世界坐标；深度由 --grip-center-depth 给（默认 0.08）
        surfaces = inner_surfaces(metrology, robot)
        depth = float(getattr(ARGS, 'grip_center_depth', .08))
        c_local = np.array([0., 0., -depth]) if surfaces is None else \
            np.array([(surfaces[0] + surfaces[1]) / 2, 0., -depth])
        c_world = pf + rf @ c_local
        tau_c = contact_torque(robot, finger_ids, sensors, c_world)
        last_tau[0] = tau_c
        last_surfaces[0] = surfaces
        torque_rows.append(np.r_[len(rows) * DT, phase, c_world, tau_c, forces])
        euler = main.q2e(robot.data.root_quat_w.torch)[0].cpu().numpy()
        rows.append(np.r_[len(rows) * DT, phase, p, payload.data.root_lin_vel_w.torch[0].cpu().numpy(),
                          pf, robot.data.root_pos_w.torch[0].cpu().numpy(),
                          float(robot.data.joint_pos.torch[0, ids[5]]), forces,
                          guard.target if guard is not None else channel.angle(channel.g),
                          np.max(np.abs(robot.data.joint_pos.torch[0, ids[:5]].cpu().numpy() - q[:5])),
                          euler, flight.ref.copy(), flight.telemetry[-1][15:19], flight.last_scale,
                          (p - pf) @ rf, flight.ref_velocity[2],
                          guard.target_force if guard is not None else 0.,
                          slip_guard.filtered_speed, slip_guard.downward_displacement])
        return p, pf, rf

    abort = None
    approach = None
    gripper_axis_world = None
    mount_angle_deg = None
    try:
        channel.g = channel.normalized(float(getattr(ARGS, 'grasp_close', .9)))
        for _ in range(240):
            tick(0)
        # 进场锚点沿用 v1（固定指内表面 + 半物宽 + 间隙）；深度同 --grip-center-depth
        hits = metrology.intersections(metrology.geometry['gripper'], .08)
        inner = float(hits.max())
        local = np.array([inner + ARGS.grasp_size / 2 + .005, 0., -float(getattr(ARGS, 'grip_center_depth', .08))])
        p, pf, rf = tick(0)
        log('1.7 初始payload=%s 固定指内表面X=%.6f 进场锚点=%s' % (p.tolist(), inner, local.tolist()))
        offset = pf + rf @ local - robot.data.root_pos_w.torch[0].cpu().numpy()
        initial_object = p.copy()
        destination = p - offset
        start = flight.ref.copy()
        approach = -rf[:, 2].copy()
        approach[2] = 0.
        approach /= np.linalg.norm(approach)
        # 安装朝向实测（0° 构型硬门）：夹爪 −Z 水平方向 vs 机体系 +X 前向
        _body_q = robot.data.root_quat_w.torch[0].cpu().numpy()
        _rf_root = rotation(_body_q)
        _body_fwd = _rf_root[:, 0].copy()
        _body_fwd[2] = 0.
        _body_fwd /= max(1e-9, np.linalg.norm(_body_fwd))
        mount_angle_deg = float(np.degrees(np.arccos(
            np.clip(float(np.dot(approach, _body_fwd)), -1.0, 1.0))))
        gripper_axis_world = (-rf[:, 2]).tolist()
        pre = destination - .20 * approach
        high = max(float(start[2]), float(pre[2])) + .15
        for i in range(300):
            u = min(1., i / 240.)
            u = u * u * (3 - 2 * u)
            flight.ref[:] = start
            flight.ref[2] = start[2] + u * (high - start[2])
            tick(1)
        high_start = flight.ref.copy()
        high_pre = pre.copy()
        high_pre[2] = high
        for i in range(900):
            u = min(1., i / 720.)
            u = u * u * (3 - 2 * u)
            flight.ref[:] = high_start + u * (high_pre - high_start)
            tick(1)
        for i in range(360):
            u = min(1., i / 300.)
            u = u * u * (3 - 2 * u)
            flight.ref[:] = high_pre + u * (pre - high_pre)
            tick(1)
        # 插入：复用 v1 门控（横差 <0.3 mm 才推进）
        from yaw90_approach import run as align_and_insert
        p, pf, rf = align_and_insert(flight, tick, initial_object, local, approach, output, log, DT)
        log('1.7 接近误差mm=%s' % (1000 * (pf + rf @ local - p)).tolist())
        if guard is not None:
            guard.enabled = True
            guard.target = float(robot.data.joint_pos.torch[0, ids[5]])
        # 闭合 + GRIP_CENTER 闭环
        cumulative_correction = np.zeros(3)
        for i in range(600):
            channel.g = channel.normalized(.9) * max(0., 1. - i / 180.)
            p, pf, rf = tick(2)
            tau_c, surfaces = last_tau[0], last_surfaces[0]
            # 晚段闭合（i∈(300,480)，指面已贴近物体）：实测两指中点对物体中心做
            # 有界横向修正；|err|<10 mm 才动作，累计修正 ±5 mm 饱和
            if 300 < i < 480 and surfaces is not None:
                obj_x = float(((p - pf) @ rf)[0])
                grip_x = (surfaces[0] + surfaces[1]) / 2
                err = obj_x - grip_x
                if abs(err) < .01:
                    step_corr = np.clip(rf[:, 0] * err * 2.0, -.0008, .0008)
                    new_cum = cumulative_correction + step_corr
                    allowed = np.clip(new_cum, -.005, .005)
                    flight.ref[:] += allowed - cumulative_correction
                    cumulative_correction = allowed
            if np.linalg.norm(p - initial_object) > .002:
                raise RuntimeError('Payload displaced before closure')
        # 接触确认门：双侧法向力 >0.01 N 且 |τ_c| ≤ 0.05 N·m
        fn_now = np.array([np.linalg.norm(s.data.normal_force_matrix_w.torch.cpu().numpy()
                                          .reshape(-1, 3).sum(0)) for s in sensors])
        tau_now = contact_torque(robot, finger_ids, sensors, pf + rf @ np.array([0., 0., -.08]))
        if not (fn_now.min() > .01 and np.linalg.norm(tau_now) <= tau_max):
            abort = dict(reason='contact confirmation failed', forces_N=fn_now.tolist(),
                         contact_torque_Nm=np.linalg.norm(tau_now), t=len(rows) * DT)
            raise RuntimeError('Contact confirmation failed: ' + str(abort))
        # 抬升 120 mm
        lift_start = flight.ref.copy()
        initial_z = float(initial_object[2])
        progress_frame = 0
        for i in range(900):
            pause = ARGS.grip_adaptive and (len(rows) * DT < slip_guard.pause_until
                                            or slip_guard.state == 'contact_lost')
            progress = min(1., progress_frame / 240.)
            flight.ref_velocity[2] = .12 * 6 * progress * (1 - progress) / 4. if progress_frame < 240 and not pause else 0.
            u = progress * progress * (3 - 2 * progress)
            flight.ref[:] = lift_start + np.array([0., 0., .12 * u])
            p, pf, rf = tick(3)
            tau_c = last_tau[0]
            if np.linalg.norm(tau_c) > tau_max:
                abort = dict(reason='contact torque exceeded during lift', contact_torque_Nm=float(np.linalg.norm(tau_c)),
                             t=len(rows) * DT)
                raise RuntimeError('Contact torque exceeded: ' + str(abort))
            if not pause:
                progress_frame += 1
            if progress_frame >= 300:
                break
        flight.ref_velocity[:] = 0.
        # 保持 3 s（180 帧）
        for i in range(180):
            p, pf, rf = tick(4)
            tau_c = last_tau[0]
            if np.linalg.norm(tau_c) > tau_max:
                abort = dict(reason='contact torque exceeded during hold', contact_torque_Nm=float(np.linalg.norm(tau_c)),
                             t=len(rows) * DT)
                raise RuntimeError('Contact torque exceeded: ' + str(abort))
    except RuntimeError as exc:
        log('1.7 中止: %s' % exc)
        if abort is None:
            abort = dict(reason=str(exc), t=len(rows) * DT)

    a = np.asarray(rows)
    tr = np.asarray(torque_rows)
    np.savez(output / 'data.npz', data=a,
             columns=np.array(['t', 'phase', 'obj_x', 'obj_y', 'obj_z', 'obj_vx', 'obj_vy', 'obj_vz',
                               'finger_x', 'finger_y', 'finger_z', 'uav_x', 'uav_y', 'uav_z', 'q_grip',
                               'normal_fixed', 'normal_moving', 'q_target', 'arm_error_rad',
                               'roll', 'pitch', 'yaw', 'ref_x', 'ref_y', 'ref_z',
                               'u0', 'u1', 'u2', 'u3', 'allocation_scale',
                               'obj_rel_x', 'obj_rel_y', 'obj_rel_z', 'ref_vz', 'force_reference_N',
                               'slip_filtered_down_speed_m_s', 'slip_down_displacement_m']))
    np.savez(output / 'contact_torque.npz', data=tr,
             columns=np.array(['t', 'phase', 'center_x', 'center_y', 'center_z',
                               'tau_x', 'tau_y', 'tau_z', 'force_fixed', 'force_moving']))
    hold = a[a[:, 1] == 4]
    lift_phase = a[np.isin(a[:, 1], [3, 4])]
    # v1 口径：保持段最小抬升
    lift = float(hold[:, 4].min() - initial_z) if len(hold) else 0.
    # 相对下滑：保持段物体在夹爪系的下沉
    hold_rel = (hold[:, 30:33] - hold[0, 30:33]) if len(hold) else np.zeros((0, 3))
    slip = float(np.max(np.maximum(-hold_rel[:, 2], 0.))) if len(hold) else float('inf')
    contact_fraction = float(np.all(hold[:, 15:17] > .01, axis=1).mean()) if len(hold) else 0.
    peak = float(a[:, 15:17].max())
    tau_hold = tr[tr[:, 1] == 4]
    tau_lift = tr[tr[:, 1] == 3]
    tau_hold_peak = float(np.linalg.norm(tau_hold[:, 5:8], axis=1).max()) if len(tau_hold) else float('inf')
    tau_lift_peak = float(np.linalg.norm(tau_lift[:, 5:8], axis=1).max()) if len(tau_lift) else float('inf')
    surfaces_end = inner_surfaces(metrology, robot)
    rf_last = rotation(robot.data.body_quat_w.torch[0, fixed].cpu().numpy())
    obj_x_end = float(((a[-1, 2:5] - a[-1, 8:11]) @ rf_last)[0]) if len(a) else None
    grip_err_mm = 1000 * abs(obj_x_end - (surfaces_end[0] + surfaces_end[1]) / 2) \
        if (surfaces_end is not None and obj_x_end is not None) else None
    passed = (abort is None and lift >= .08 and slip < .005 and contact_fraction > .95
              and peak <= 4. and tau_hold_peak <= tau_max)
    summary = dict(task='1.7 grasp closed loop (GRIP_CENTER + contact torque)',
                   pass_=bool(passed), seed=ARGS.grasp_seed,
                   lift_min_mm=lift * 1000, hold_relative_slip_mm=slip * 1000,
                   bilateral_contact_pct=contact_fraction * 100, force_peak_N=peak,
                   tau_lift_peak_Nm=tau_lift_peak, tau_hold_peak_Nm=tau_hold_peak,
                   grip_center_final_error_mm=grip_err_mm,
                   hold_duration_s=len(hold) * DT, abort=abort,
                   object='%.3f kg / %.1f mm cube, mu %.2f, jitter +-%.3f mm'
                          % (float(ARGS.grasp_mass), float(ARGS.grasp_size) * 1000.0,
                             float(ARGS.grasp_friction), float(ARGS.grasp_jitter) * 1000.0),
                   object_mass_kg=float(ARGS.grasp_mass),
                   object_size_m=float(ARGS.grasp_size),
                   object_friction=float(ARGS.grasp_friction),
                   approach_direction_world=(approach.tolist() if approach is not None else None),
                   gripper_axis_world=gripper_axis_world,
                   mount_angle_vs_body_x_deg=mount_angle_deg,
                   dt=DT, grip_center_depth_m=.08, tau_max_Nm=tau_max,
                   contact_torque_approx='sensor-origin moment arms; finger scale ~10 mm, honestly noted',
                   criteria=dict(lift_mm_min=80, hold_s=3, slip_mm_max=5, contact_pct_min=95,
                                 force_peak_N_max=4, tau_hold_peak_Nm_max=0.05))
    import json
    (output / 'summary.json').write_text(json.dumps(summary, indent=2), encoding='utf-8')
    log('1.7 抓取 %s seed=%d lift=%.1fmm slip=%.3fmm contact=%.1f%% tau_hold=%.4fNm abort=%s'
        % ('PASS' if passed else 'FAIL', ARGS.grasp_seed, lift * 1000, slip * 1000,
           contact_fraction * 100, tau_hold_peak, abort))
    return q
