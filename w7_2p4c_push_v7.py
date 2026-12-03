# -*- coding: utf-8 -*-
"""w7_2p4c_push_v7.py -- ⑤ 推 七版（接触点下移 12 mm + 楔入闸下移到 −12 mm）

protocol: results/w7_2p4c_0deg/t5_v7/protocol.md（Chief 2026-11-08 批）
依据 t5_v6 实测：`K_FF=0` 后高度控制变好（`frac_in_tol` 3.2%→51%），但**接触起点仍在上半区**
（`dz` 首帧 +6.59 mm）→ 一推上去机体被反作用抬起、指尖爬到方块顶（`tip_z 1.038 > 顶 1.030`），
合力 3.5–4.3 N 全是竖直承重、上限闸把 `v_x` 压 0，物体先被推到 0.110 又被蹭回 0.082。
v7 只动三处（判据不动）：
  1. 接触建立后**下压 12 mm**（`DZ_CONTACT_BIAS`）→ 接触点落到 `dz≈−5 mm` 下半区，
     水平推力的反作用有**向下**分量，把机体压住（v3 自然落点 −9 mm 就是这种稳定工况）；
  2. **楔入闸阈值 −3 → −12 mm**（原阈值会与目标工作带 `[−8,+2]` 直接打架）；
  3. 下压后**重新确认接触**（`F > 0.05 N`）再进推进循环（v6 后半段就是接触丢了还在空推）。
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
DZ_TOL = 0.003            # Δz 死区 3 mm
DZ_RATE_MAX = 0.001       # Chief 2026-11-08 批：限速 0.3 → ≥1.0 mm/帧，须证明不再饱和
DZ_K = 0.20               # 残差比例增益
K_FF = 0.0                # v6：关掉俯仰前馈（v5 实测它把指尖抬过方块顶）。
                          # 原值 0.00412 = 4.12 mm/度，由 v3 接触段回归得到——那段尖端
                          # 被方块约束，自由段用它必然过冲（v5：dz +6.59 → +25.5 mm）
F_TARGET = 1.5            # 力闭环目标（=1.18 N 起滑线 +27% 余量，Chief 定）
F_MIN = 1.0               # 低于此值全力推进
K_F = 0.6e-3              # 力误差 → 推进速率 [m/帧/N]
V_ADV_MIN = 0.00005       # 最小推进蠕动 0.05 mm/帧
V_ADV_MAX = 0.0008        # 推进限速 0.8 mm/帧（防冲）
ERR_X_MAX = 0.030         # 防冲：ref_x − tip_x 相对初始偏置 >30 mm 即停推进
WEDGE_DZ = -0.012         # v7：楔入防护下移到 −12 mm（原 −3 mm 会与目标工作带 [−8,+2] 打架）
WEDGE_EXIT = -0.010       # 抬到 dz ≥ −10 mm 才恢复推进
WEDGE_RISE = 0.0006       # 抬升速率 0.6 mm/帧
DZ_CONTACT_BIAS = 0.012   # v7：接触建立后下压 12 mm，把接触点从 +6.6mm（上半区）挪到 ≈−5mm
CEIL_DZ = 0.010           # v5 上限闸：dz > +10 mm 判"骑顶"（方块顶面在 +15 mm）
CEIL_EXIT = 0.005         # 降回 dz ≤ +5 mm 才恢复推进
CEIL_DROP = 0.0006        # 下降速率 0.6 mm/帧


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
    out = Path(ARGS.t5_v7_output or str(Path(_BASE) / "results/w7_2p4c_0deg/t5_v7/tmp"))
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

    def force_vec():
        return sum((s.data.normal_force_matrix_w.torch.cpu().numpy().reshape(-1, 3).sum(0))
                   for s in sensors)

    def force_now():
        # 合向量模（保留给「接触峰力 ≤4 N」判据与记录，逐字同 90°）
        return float(np.linalg.norm(force_vec()))

    def force_x_now():
        # v5：只取 +x 推进方向的分量（v4 用合向量，把"骑在方块顶上"的竖直承重力
        # 当成了推力，力环看到 3.9 N 就把推进收死）——取 x 分量绝对值，规避符号约定
        return abs(float(force_vec()[0]))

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
        # v4：接触面固定为方案 3 的**闭合指尖端面**（t5_v3_dz 已证明接触稳定；不再给开关）
        local = np.array([0.0, 0.0, tip_z - ARGS.grasp_size / 2 - .005])
        anchor_mode = "tip_end_face"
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
        # ---- v7：接触建立后下压 12 mm（接触点从上半区 → 下半区），再确认接触 ----
        dz_before_bias = None
        pf_b = robot.data.body_pos_w.torch[0, fixed].cpu().numpy()
        rf_b = rotation(robot.data.body_quat_w.torch[0, fixed].cpu().numpy())
        p_b = payload.data.root_pos_w.torch[0].cpu().numpy()
        dz_before_bias = float((pf_b + rf_b @ np.array([0., 0., tip_z]))[2] - p_b[2])
        flight.ref[2] -= DZ_CONTACT_BIAS
        contact_recheck_frames = 0
        recontacted = False
        for i in range(180):
            set_target(q)
            step(sample(q))
            contact_recheck_frames = i + 1
            if force_now() > 0.05:
                recontacted = True
                break
            flight.ref[0] += 0.0001          # 最多前进 18 mm 找回接触
        if not recontacted:
            raise RuntimeError("contact lost after dz bias %.1f mm" % (DZ_CONTACT_BIAS * 1e3))
        pf_a = robot.data.body_pos_w.torch[0, fixed].cpu().numpy()
        rf_a = rotation(robot.data.body_quat_w.torch[0, fixed].cpu().numpy())
        p_a = payload.data.root_pos_w.torch[0].cpu().numpy()
        dz_after_bias = float((pf_a + rf_a @ np.array([0., 0., tip_z]))[2] - p_a[2])
        # ---- v2 推进 + 制动（物体实测 x 触发）----
        j_hold = [robot.data.joint_pos.torch[0, ids[:6]].cpu().numpy().copy()]
        sweep_start = flight.ref.copy()
        q_cmd = q.copy()
        repress = 0                     # repress 已按 Chief 令取消（字段保留恒 0）
        err_x0 = None                   # 防冲基线：(ref_x − tip_x) 的初始偏置
        pitch_prev = None
        v_sat_frames = 0                # dz_cmd 撞限速的帧数（Chief 要求报饱和占比）
        wedge_events = 0
        ceiling_events = 0
        fx_hist = []
        push_frames = 0
        for i in range(1500):
            p = payload.data.root_pos_w.torch[0].cpu().numpy().copy()
            f = force_now()
            fx = force_x_now()
            if p[0] >= TARGET_X:
                break
            # ---- 姿态 / 指尖实测 ----
            dr_z = float(robot.data.root_pos_w.torch[0][2])
            eul_d = main.q2e(robot.data.root_quat_w.torch)[0].cpu().numpy()
            dr_pitch = float(eul_d[1]) * 57.29577951308232
            dr_roll = float(eul_d[0]) * 57.29577951308232
            pf_c = robot.data.body_pos_w.torch[0, fixed].cpu().numpy()
            rf_c = rotation(robot.data.body_quat_w.torch[0, fixed].cpu().numpy())
            tip_c = pf_c + rf_c @ np.array([0., 0., tip_z])
            dz_i = float(tip_c[2] - p[2])
            if pitch_prev is None:
                pitch_prev = dr_pitch
            if err_x0 is None:
                err_x0 = float(flight.ref[0] - tip_c[0])
            fx_hist.append(fx)
            # ---- ① 楔入防护（硬约束）：dz < −3 mm 立刻停推进；dz > +10 mm 判"骑顶" ----
            wedged = bool(dz_i < WEDGE_DZ)
            if wedged:
                wedge_events += 1
            ceiling = bool(dz_i > CEIL_DZ)
            if ceiling:
                ceiling_events += 1
            # ---- ② 力闭环：推进速率由**方向分辨**的接触力决定（只用 F_x，目标 1.5 N）----
            if p[0] >= BRAKE_X:
                v_x = 0.0005                                  # 制动段爬行 ≤0.5 mm/帧
            else:
                v_x = float(np.clip(K_F * (F_TARGET - fx), V_ADV_MIN, V_ADV_MAX))
                if float(flight.ref[0] - tip_c[0]) - err_x0 > ERR_X_MAX:
                    v_x = 0.0                                 # 防冲：ref 超前 >30 mm 即停推
                if wedged or ceiling:
                    v_x = 0.0
            flight.ref[0] = min(flight.ref[0] + v_x, TARGET_X)
            # ---- ③ 俯仰前馈 + 残差 Δz 调节（限速 1 mm/帧）----
            dz_cmd = K_FF * (dr_pitch - pitch_prev)           # 前馈：4.12 mm/度
            if abs(dz_i) > DZ_TOL:
                dz_cmd += float(np.clip(-DZ_K * (dz_i - math.copysign(DZ_TOL, dz_i)),
                                        -DZ_RATE_MAX, DZ_RATE_MAX))
            if dz_i < WEDGE_EXIT and (wedged or wedge_events):
                dz_cmd = max(dz_cmd, WEDGE_RISE)              # 楔入恢复：抬升优先
            if dz_i > CEIL_EXIT and (ceiling or ceiling_events):
                dz_cmd = min(dz_cmd, -CEIL_DROP)              # 骑顶恢复：下降优先
            dz_cmd = float(np.clip(dz_cmd, -DZ_RATE_MAX, DZ_RATE_MAX))
            if abs(dz_cmd) >= 0.999 * DZ_RATE_MAX:
                v_sat_frames += 1
            flight.ref[2] += dz_cmd
            pitch_prev = dr_pitch
            push_frames += 1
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
                              tip_w[2] - p[2], dz_cmd, dr_z, dr_pitch, dr_roll, v_x])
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
                              tip_w[2] - p[2], 0.0, 0.0, 0.0, 0.0, 0.0])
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
                              tip_w[2] - p[2], 0.0, 0.0, 0.0, 0.0, 0.0])
            forces.append(f)
            phases.append("verify")
            if abs(p[0] - TARGET_X) <= 0.02 and abs(p[1] - 2.0) <= 0.03 \
                    and abs(p[2] - 1.015) <= 0.005:
                ok_frames += 1
    except RuntimeError as exc:
        log("t5_v7 中止: %s" % exc)
        abort = dict(reason=str(exc))
    a = np.asarray(rows) if rows else np.zeros((0, 16))
    ph = np.asarray(phases) if phases else np.zeros(0, dtype="<U8")
    push_sel = np.isin(ph, ["sweep", "brake"]) if a.size else np.zeros(0, dtype=bool)
    dz_push = np.abs(a[push_sel, 9]) if a.size else np.zeros(0)
    dz_stats = dict(rule="dz_tip_minus_obj -> 0 +/- 3 mm (push phase only)",
                    tol_mm=DZ_TOL * 1000., rate_max_mm_per_frame=DZ_RATE_MAX * 1000.,
                    k=DZ_K, k_ff_mm_per_deg=K_FF * 1000., n_frames=int(dz_push.size),
                    mean_abs_mm=float(dz_push.mean() * 1000.) if dz_push.size else None,
                    max_abs_mm=float(dz_push.max() * 1000.) if dz_push.size else None,
                    frac_in_tol=float((dz_push <= DZ_TOL).mean()) if dz_push.size else None,
                    first_mm=float(a[push_sel, 9][0] * 1000.) if dz_push.size else None,
                    last_mm=float(a[push_sel, 9][-1] * 1000.) if dz_push.size else None)
    # ---- Chief 要求的三项报数：力水平 / 饱和占比 / 楔入 ----
    ps = a[push_sel] if a.size else np.zeros((0, 16))
    fp = ps[:, 3] if ps.size else np.zeros(0)
    fx_arr = np.asarray(fx_hist) if fx_hist else np.zeros(0)
    force_stats = dict(f_target_N=F_TARGET, n_frames=int(fp.size),
                       mean_N=float(fp.mean()) if fp.size else None,
                       p95_N=float(np.percentile(fp, 95)) if fp.size else None,
                       max_N=float(fp.max()) if fp.size else None,
                       frac_above_target=float((fp >= F_TARGET).mean()) if fp.size else None,
                       frac_above_slip=float((fp >= 1.18).mean()) if fp.size else None,
                       # v5：方向分辨（+x）力统计——闭环用的是这一组
                       fx_mean_N=float(fx_arr.mean()) if fx_arr.size else None,
                       fx_p95_N=float(np.percentile(fx_arr, 95)) if fx_arr.size else None,
                       fx_max_N=float(fx_arr.max()) if fx_arr.size else None,
                       fx_frac_above_target=float((fx_arr >= F_TARGET).mean())
                       if fx_arr.size else None,
                       fx_frac_above_slip=float((fx_arr >= 1.18).mean())
                       if fx_arr.size else None)
    sat_frac = (float(v_sat_frames) / float(push_frames)) if push_frames else None
    dx = (ps[:, 6] - ps[:, 0]) if ps.size else np.zeros(0)      # tip_x − obj_x
    inband = ((ps[:, 8] >= ps[:, 2] - 0.015) & (ps[:, 8] <= ps[:, 2] + 0.015)
              & (ps[:, 3] > 0.05)) if ps.size else np.zeros(0, dtype=bool)
    pen_mm = (float(np.max(np.clip(dx[inband] + 0.015, 0.0, 0.015)) * 1000.)
              if dx.size and inband.any() else 0.0)
    wedge_stats = dict(rule="dz < -3 mm -> stop advancing, raise until dz >= -1 mm",
                       dz_thresh_mm=WEDGE_DZ * 1000., exit_mm=WEDGE_EXIT * 1000.,
                       rise_mm_per_frame=WEDGE_RISE * 1000., events=int(wedge_events),
                       dx_min_mm=float(dx.min() * 1000.) if dx.size else None,
                       max_penetration_mm=pen_mm,
                       note="penetration = tip inside cube back face while at cube height")
    ceiling_stats = dict(rule="dz > +10 mm -> riding on top: stop advancing, lower until "
                              "dz <= +5 mm", dz_thresh_mm=CEIL_DZ * 1000.,
                         exit_mm=CEIL_EXIT * 1000., drop_mm_per_frame=CEIL_DROP * 1000.,
                         events=int(ceiling_events))
    f_peak = float(np.max(np.asarray(forces))) if forces else float("inf")
    ok_frames = locals().get("ok_frames", 0)
    held = ok_frames >= 119 if a.size else False
    passed = (abort is None and held and f_peak <= 4.0)
    summary = dict(task="2.4c task push (v7: contact 12mm lower + wedge guard at -12mm)",
                   seed=seed,
                   pass_=bool(passed), contact_force_peak_N=f_peak,
                   target_x=TARGET_X, final_obj_pos=(a[-1, :3].tolist() if a.size else None),
                   verify_ok_frames=int(ok_frames) if a.size else 0,
                   lift_drag_mm=lift_drag_mm, repress_count=0,
                   repress_disabled=True, dz_stats=dz_stats,
                   force_stats=force_stats, dz_saturated_frac=sat_frac,
                   dz_saturated_frames=int(v_sat_frames), push_frames=int(push_frames),
                   wedge_stats=wedge_stats, ceiling_stats=ceiling_stats,
                   dz_contact_bias_mm=DZ_CONTACT_BIAS * 1000.,
                   dz_before_bias_mm=(None if dz_before_bias is None
                                      else dz_before_bias * 1000.),
                   dz_after_bias_mm=(None if locals().get("dz_after_bias") is None
                                     else dz_after_bias * 1000.),
                   contact_recheck_frames=int(locals().get("contact_recheck_frames", 0)),
                   anchor_mode=locals().get("anchor_mode", "inner_surface"),
                   anchor_local_m=(locals().get("local").tolist()
                                   if locals().get("local") is not None else None),
                   tip_z_m=locals().get("tip_z"), inner_surface_x_m=locals().get("inner"),
                   abort=abort,
                   criteria=dict(x_tol_mm=20, y_tol_mm=30, z_tol_mm=5,
                                 force_peak_N_max=4, verify_s=2),
                   honesty="v7 = v6 (K_FF=0, F_x force loop, ceiling+wedge guards) + contact "
                           "point moved down 12 mm after contact (dz +6.6 -> about -5 mm, so "
                           "the horizontal push reaction pushes the body DOWN instead of up) "
                           "+ wedge guard threshold moved to -12 mm so it cannot fight the "
                           "target band [-8,+2] mm + contact re-confirmation before pushing; "
                           "criteria unchanged")
    (out / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    np.savez(out / "data.npz", data=a,
             columns=np.array(["obj_x", "obj_y", "obj_z", "contact_N", "ref_x",
                      "ref_z", "tip_x", "tip_y", "tip_z", "dz_tip_minus_obj",
                      "dz_cmd_m", "drone_z", "drone_pitch_deg", "drone_roll_deg",
                      "v_adv_m"]),
             phases=np.array(phases))
    log("t5_v7 seed=%d %s f_peak=%.3fN f_mean=%.3fN ok=%d lift_drag=%.2fmm final=%s"
        " wedge=%d sat=%.2f"
        % (seed, "PASS" if passed else "FAIL", f_peak,
           force_stats["mean_N"] or 0.0, summary["verify_ok_frames"],
           lift_drag_mm, summary["final_obj_pos"], wedge_events, sat_frac or 0.0))
    return q_cmd
