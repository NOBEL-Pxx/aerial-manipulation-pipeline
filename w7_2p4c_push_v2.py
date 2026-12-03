# -*- coding: utf-8 -*-
"""w7_2p4c_push_v2.py -- ⑤ 推 二版控制律（滑越防护 + 物体实测 x 制动 + 抬升断接触）

protocol: results/w7_2p4c_0deg/t5_v2/protocol.md（Chief 已批；判据与 90° 逐字同）。
基于 w7_2p4c_tasks.run_push 的既有流程（进场/接触建立/修正器 hold），仅替换推进与
停止段控制律；不改 w7_2p4c_tasks.py。
"""
import json
import math
from pathlib import Path

import numpy as np

_BASE = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划"
SIG = 0.5
DU_MAX = 0.02
TARGET_X = 0.45
BRAKE_X = 0.40
LIFT_MM = 5.0
LIFT_DRAG_MAX_MM = 2.0
REPRESS_MAX = 10          # 仅历史；v3 起 repress 已按 Chief 令取消（恒 0）
DZ_TOL = 0.003            # Δz 调节死区 3 mm（目标 0 ± 3 mm；Chief 2026-11-08 批）
DZ_RATE_MAX = 0.0003      # 垂直修正限速 ≤ 0.3 mm/帧
DZ_K = 0.20               # 比例增益：1 mm 偏差 → 0.2 mm/帧，>1.5 mm 饱和


def mlp(W1, b1, W2, b2, x):
    x = np.asarray(x)
    if x.ndim == 1:
        x = x[:, None]
    return (W2 @ np.maximum(W1 @ x + b1[:, None], 0) + b2[:, None]).squeeze()


def run(c):
    import __main__ as main
    DT, ARGS = main.DT, main.ARGS
    log = main.log
    seed = ARGS.w7_2p4c_seed
    out = Path(ARGS.t5_v2_output or str(Path(_BASE) / "results/w7_2p4c_0deg/t5_v2/tmp"))
    out.mkdir(parents=True, exist_ok=True)
    if (out / "summary.json").exists():
        raise RuntimeError("Refusing overwrite")

    robot = c["follower"]
    flight = c["flight"]
    step = c["physics_step"]
    sample = c["source_sample"]
    set_target = c["set_leader_target"]
    ids = c["follower_ids"]
    payload = c["scene"]["payload"]
    sensors = [c["scene"]["grasp_fixed"], c["scene"]["grasp_moving"]]
    channel = c["gripper_channel"]

    from grasp_1p7 import inner_surfaces, contact_torque  # noqa: F401（口径保留）
    from gripper_metrology import rotation, FingerMetrology
    metrology = FingerMetrology(c["simulation"].stage,
                                "/World/envs/env_0/Follower")
    finger_ids = [list(robot.body_names).index("gripper"),
                  list(robot.body_names).index("moving_jaw_so101_v1")]
    fixed = finger_ids[0]

    m = np.load(ARGS.w7_2p4c_model or str(Path(_BASE) / "results/w7_2p4_corr/models_r3.npz"))
    xmu, xsd = m["xmu"], m["xsd"]
    tmu, tsd = m["tmu"], m["tsd"]
    dmu, dsd = m["dmu"], m["dsd"]

    def state28():
        q = robot.data.root_quat_w.torch
        R = main.rotation_matrix(q)[0]
        masses = robot.data.body_mass.torch[0]
        com = (robot.data.body_com_pos_w.torch[0] * masses[:, None]).sum(0) / masses.sum()
        pos = robot.data.root_pos_w.torch[0]
        row = flight.telemetry[-1].copy()
        return np.r_[robot.data.joint_pos.torch[0, ids].cpu().numpy(),
                     pos.cpu().numpy(),
                     robot.data.root_lin_vel_w.torch[0].cpu().numpy(),
                     main.q2e(q)[0].cpu().numpy(),
                     (R.T @ robot.data.root_ang_vel_w.torch[0]).cpu().numpy(),
                     (R.T @ (com - pos)).cpu().numpy(),
                     row[9:12], row[15:19]].astype(np.float64)

    def force_now():
        return float(sum(np.linalg.norm(
            s.data.normal_force_matrix_w.torch.cpu().numpy().reshape(-1, 3).sum(0))
            for s in sensors))

    channel.closed = -.1
    channel.g = channel.normalized(0.0)
    q = c["leader_home"].copy()
    q[4] = math.pi / 2
    rows, forces, phases = [], [], []
    abort = None
    lift_drag_mm = 0.0
    try:
        for i in range(240):
            set_target(q)
            step(sample(q))
        # ---- 进场（同 run_push：升/平移/降）----
        p0 = payload.data.root_pos_w.torch[0].cpu().numpy().copy()
        pf0 = robot.data.body_pos_w.torch[0, fixed].cpu().numpy().copy()
        rf0 = rotation(robot.data.body_quat_w.torch[0, fixed].cpu().numpy())
        hits = metrology.intersections(metrology.geometry["gripper"], .08)
        inner = float(hits.max())
        # 方案 3（推面几何）：用**闭合指尖端面**做接触面，替换内表面锚点。
        # 指尖端面 = 固定指网格在体坐标下的最小 z（手指长轴为 −Z，最前端 104.425 mm）。
        # 锚点 = 端面前方「半物宽 + 5 mm」，横向居中（闭合时两指并拢）。
        tip_z = float(metrology.geometry["gripper"][..., 2].min())
        if getattr(ARGS, "t5_tip_anchor", False):
            local = np.array([0.0, 0.0, tip_z - ARGS.grasp_size / 2 - .005])
            anchor_mode = "tip_end_face"
        else:
            local = np.array([inner + ARGS.grasp_size / 2 + .005, 0., -.08])
            anchor_mode = "inner_surface"
        offset = pf0 + rf0 @ local - robot.data.root_pos_w.torch[0].cpu().numpy()
        destination = p0 - offset
        start = flight.ref.copy()
        approach = -rf0[:, 2].copy()
        approach[2] = 0.
        approach /= np.linalg.norm(approach)
        pre = destination - .20 * approach
        high = max(float(start[2]), float(pre[2])) + .15
        for i in range(300):
            u = min(1., i / 240.)
            u = u * u * (3 - 2 * u)
            flight.ref[:] = start
            flight.ref[2] = start[2] + u * (high - start[2])
            set_target(q)
            step(sample(q))
        hs, hp = flight.ref.copy(), pre.copy()
        hp[2] = high
        for i in range(900):
            u = min(1., i / 720.)
            u = u * u * (3 - 2 * u)
            flight.ref[:] = hs + u * (hp - hs)
            set_target(q)
            step(sample(q))
        for i in range(360):
            u = min(1., i / 300.)
            u = u * u * (3 - 2 * u)
            flight.ref[:] = hp + u * (pre - hp)
            set_target(q)
            step(sample(q))
        # ---- 接触建立（同 run_push，0.35 m 预算）----
        flight.ref[2] += 0.010
        for i in range(30):
            set_target(q)
            step(sample(q))
        contacted = False
        for i in range(350):
            set_target(q)
            step(sample(q))
            f = force_now()
            if f > 0.05:
                contacted = True
                break
            flight.ref[0] += 0.001
        if not contacted:
            raise RuntimeError("contact not established in 0.35 m budget")
        # ---- v2 推进 + 制动（物体实测 x 触发）----
        j_hold = [robot.data.joint_pos.torch[0, ids[:6]].cpu().numpy().copy()]
        sweep_start = flight.ref.copy()
        q_cmd = q.copy()
        repress = 0                     # repress 已按 Chief 令取消（字段保留恒 0）
        for i in range(1500):
            p = payload.data.root_pos_w.torch[0].cpu().numpy().copy()
            f = force_now()
            if p[0] >= TARGET_X:
                break
            if p[0] >= BRAKE_X:
                flight.ref[0] = min(flight.ref[0] + 0.0005, TARGET_X)   # 爬行 ≤0.5mm/帧
            elif f > 1.0:
                flight.ref[0] += 0.0005                                   # 半速档
            else:
                flight.ref[0] += 0.001                                   # 常规推进（不再回压重贴）
            # ---- Δz 调节：仅推进段，目标 dz_tip_minus_obj → 0 ± 3 mm ----
            pf_c = robot.data.body_pos_w.torch[0, fixed].cpu().numpy()
            rf_c = rotation(robot.data.body_quat_w.torch[0, fixed].cpu().numpy())
            dz_i = float((pf_c + rf_c @ np.array([0., 0., tip_z]))[2] - p[2])
            dz_cmd = 0.0
            if abs(dz_i) > DZ_TOL:
                dz_cmd = float(np.clip(-DZ_K * (dz_i - math.copysign(DZ_TOL, dz_i)),
                                       -DZ_RATE_MAX, DZ_RATE_MAX))
            flight.ref[2] += dz_cmd
            # ---- 诊断列（只记录，不参与控制）：机体高度与姿态 ----
            dr_z = float(robot.data.root_pos_w.torch[0][2])
            eul_d = main.q2e(robot.data.root_quat_w.torch)[0].cpu().numpy()
            dr_pitch = float(eul_d[1]) * 57.29577951308232
            dr_roll = float(eul_d[0]) * 57.29577951308232
            j_now = robot.data.joint_pos.torch[0, ids[:6]].cpu().numpy()
            s28 = state28()
            tgt = np.zeros((8, 6))
            tgt[:, :6] = j_hold[0] - j_now
            tgt[:, 5] = 0.0
            cond = np.clip(np.concatenate(
                [(s28 - xmu) / xsd, ((tgt.reshape(-1) - tmu) / tsd)]),
                -5.0, 5.0).astype(np.float32)
            z = np.zeros(48, np.float32)                                   # z=0 确定性（同 90° 判据口径）
            v = mlp(m["cW1"], m["cb1"], m["cW2"], m["cb2"],
                    np.concatenate([cond, z]).astype(np.float32))
            du_norm = z - SIG * v
            du = np.clip((du_norm * dsd + dmu).reshape(8, 6), -DU_MAX, DU_MAX)
            du[:, 5] = 0.0
            q_cmd[:6] = q_cmd[:6] + du[0]
            set_target(q_cmd)
            step(sample(q_cmd))
            pf_now = robot.data.body_pos_w.torch[0, fixed].cpu().numpy()
            rf_now = rotation(robot.data.body_quat_w.torch[0, fixed].cpu().numpy())
            tip_w = pf_now + rf_now @ np.array([0., 0., tip_z])
            rows.append(np.r_[p, f, flight.ref[0], flight.ref[2], tip_w,
                              tip_w[2] - p[2], dz_cmd, dr_z, dr_pitch, dr_roll])
            forces.append(f)
            phases.append("brake" if p[0] >= BRAKE_X else "sweep")
        # ---- 抬升断接触（Chief 约束：|Δobject_xy| ≤ 2 mm）----
        pre_xy = payload.data.root_pos_w.torch[0].cpu().numpy()[:2].copy()
        for i in range(30):
            set_target(q_cmd)
            step(sample(q_cmd))
            flight.ref[2] += LIFT_MM / 1000.0 / 30.0
            p = payload.data.root_pos_w.torch[0].cpu().numpy().copy()
            f = force_now()
            pf_now = robot.data.body_pos_w.torch[0, fixed].cpu().numpy()
            rf_now = rotation(robot.data.body_quat_w.torch[0, fixed].cpu().numpy())
            tip_w = pf_now + rf_now @ np.array([0., 0., tip_z])
            rows.append(np.r_[p, f, flight.ref[0], flight.ref[2], tip_w,
                              tip_w[2] - p[2], 0.0, 0.0, 0.0, 0.0])
            forces.append(f)
            phases.append("lift")
        post_xy = payload.data.root_pos_w.torch[0].cpu().numpy()[:2].copy()
        lift_drag_mm = float(np.linalg.norm(post_xy - pre_xy) * 1000.0)
        if lift_drag_mm > LIFT_DRAG_MAX_MM:
            raise RuntimeError("lift drag %.2f mm > %.1f mm" %
                               (lift_drag_mm, LIFT_DRAG_MAX_MM))
        # ---- verify 2 s ----
        ok_frames = 0
        for i in range(120):
            set_target(q_cmd)
            step(sample(q_cmd))
            p = payload.data.root_pos_w.torch[0].cpu().numpy().copy()
            f = force_now()
            pf_now = robot.data.body_pos_w.torch[0, fixed].cpu().numpy()
            rf_now = rotation(robot.data.body_quat_w.torch[0, fixed].cpu().numpy())
            tip_w = pf_now + rf_now @ np.array([0., 0., tip_z])
            rows.append(np.r_[p, f, flight.ref[0], flight.ref[2], tip_w,
                              tip_w[2] - p[2], 0.0, 0.0, 0.0, 0.0])
            forces.append(f)
            phases.append("verify")
            if abs(p[0] - TARGET_X) <= 0.02 and abs(p[1] - 2.0) <= 0.03 \
                    and abs(p[2] - 1.015) <= 0.005:
                ok_frames += 1
    except RuntimeError as exc:
        log("t5_v2 中止: %s" % exc)
        abort = dict(reason=str(exc))
    a = np.asarray(rows) if rows else np.zeros((0, 15))
    ph = np.asarray(phases) if phases else np.zeros(0, dtype="<U8")
    push_sel = np.isin(ph, ["sweep", "brake"]) if a.size else np.zeros(0, dtype=bool)
    dz_push = np.abs(a[push_sel, 9]) if a.size else np.zeros(0)
    dz_stats = dict(rule="dz_tip_minus_obj -> 0 +/- 3 mm (push phase only)",
                    tol_mm=DZ_TOL * 1000., rate_max_mm_per_frame=DZ_RATE_MAX * 1000.,
                    k=DZ_K, n_frames=int(dz_push.size),
                    mean_abs_mm=float(dz_push.mean() * 1000.) if dz_push.size else None,
                    max_abs_mm=float(dz_push.max() * 1000.) if dz_push.size else None,
                    frac_in_tol=float((dz_push <= DZ_TOL).mean()) if dz_push.size else None,
                    first_mm=float(a[push_sel, 9][0] * 1000.) if dz_push.size else None,
                    last_mm=float(a[push_sel, 9][-1] * 1000.) if dz_push.size else None)
    f_peak = float(np.max(np.asarray(forces))) if forces else float("inf")
    ok_frames = locals().get("ok_frames", 0)
    held = ok_frames >= 119 if a.size else False
    passed = (abort is None and held and f_peak <= 4.0)
    summary = dict(task="2.4c task push (v2 control law)", seed=seed,
                   pass_=bool(passed), contact_force_peak_N=f_peak,
                   target_x=TARGET_X, final_obj_pos=(a[-1, :3].tolist() if a.size else None),
                   verify_ok_frames=int(ok_frames) if a.size else 0,
                   lift_drag_mm=lift_drag_mm, repress_count=0,
                   repress_disabled=True, dz_stats=dz_stats,
                   anchor_mode=locals().get("anchor_mode", "inner_surface"),
                   anchor_local_m=(locals().get("local").tolist()
                                   if locals().get("local") is not None else None),
                   tip_z_m=locals().get("tip_z"), inner_surface_x_m=locals().get("inner"),
                   abort=abort,
                   criteria=dict(x_tol_mm=20, y_tol_mm=30, z_tol_mm=5,
                                 force_peak_N_max=4, verify_s=2),
                   honesty="v3: slip-over guard (force-paced) + braking on measured "
                           "obj_x + dz regulation (0+/-3mm, <=0.3mm/frame, push phase "
                           "only) + repress removed (Chief 2026-11-08) + 5mm lift break "
                           "(drag<=2mm); corrector rfull_r3 z=0 hold; criteria unchanged")
    (out / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    np.savez(out / "data.npz", data=a,
             columns=np.array(["obj_x", "obj_y", "obj_z", "contact_N", "ref_x",
                      "ref_z", "tip_x", "tip_y", "tip_z", "dz_tip_minus_obj",
                      "dz_cmd_m", "drone_z", "drone_pitch_deg", "drone_roll_deg"]),
             phases=np.array(phases))
    log("t5_v2 seed=%d %s f_peak=%.3fN ok=%d lift_drag=%.2fmm final=%s"
        % (seed, "PASS" if passed else "FAIL", f_peak, summary["verify_ok_frames"],
           lift_drag_mm, summary["final_obj_pos"]))
    return q_cmd
