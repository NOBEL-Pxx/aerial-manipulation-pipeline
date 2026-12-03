# -*- coding: utf-8 -*-
"""w7_2p4c_place_v4.py -- 2.4c ④ 放置 · 四版（下降横向环每帧 + 释放前稳定闸）

protocol：results/w7_2p4c_0deg_place_v4/protocol.md（Chief 2026-11-08 批）
与 v3 修订 1 的差异只有两处（判据不动）：
  1. 下降段横向闭环从「每 5 帧、增益 0.05」改为「**每帧、增益 0.08**」——v3c 实测下降段
     仍漂 +5 mm，把落座偏置推到 8.4 mm（物理稳定窗只有 ±10 mm，因为柱顶 20×20、方块 30×30）；
  2. 松爪前加**稳定闸**：在下降高度上继续用对准段同一套 P+梯形律把物体拉向柱心，
     要求 `|e| ≤ 3 mm` 且 `|Δe| ≤ 0.15 mm/帧` 连续 20 帧才松爪；预算 200 帧，
     到期照常释放并记 `release_gate_ok=false`（不掩盖、不延长判据）。
对准/下降/后撤/verify 其余逐字同 v3 修订 1；判据一字不动。
"""
import json
import math
from pathlib import Path

import numpy as np


def run(c):
    import __main__ as main
    import grasp_1p7

    DT, ARGS = main.DT, main.ARGS
    log = main.log
    seed = ARGS.w7_2p4c_seed
    out = Path(ARGS.w7_2p4c_output)
    out.mkdir(parents=True, exist_ok=True)
    if (out / "summary.json").exists():
        raise RuntimeError("Refusing overwrite")

    robot, flight = c["follower"], c["flight"]
    step, sample = c["physics_step"], c["source_sample"]
    set_target = c["set_leader_target"]
    ids = c["follower_ids"]
    payload = c["scene"]["payload"]
    channel = c["gripper_channel"]

    # ---- 预注册参数（protocol §3）----
    # 对准段（v3 新）：t4 扫频辨识 v3_gains.json —— x Kp=0.588 / y Kp=0.600，
    #   L=0.193/0.201 s，ωc=0.290/0.294 rad/s，死区 3 mm，输出限幅 ±1 mm/帧。
    ALIGN_TOL = 0.003
    DE_SET = 0.0005          # 修订 1：收敛还要求 |Δe| ≤ 0.5 mm/帧（速度条件，防过零点误冻结）
    FREEZE_FRAMES = 20       # 首次满足（位置+速度）后立即冻结 ref，再保持 20 帧做验证
    ALIGN_MAX = 1400         # 修订 1：600→1400（≈23 s）。v3 实测包络 ζ≈0.17、降到 3 mm
                             # 需 ≈1290 帧（21 s），1400 留余量；时间不进判据（调度参数）
    KP_X = 0.588
    KP_Y = 0.600
    V_XY_MAX = 0.001         # m/帧（1 mm/帧）
    A_XY_MAX = 0.00002       # m/帧²（0.02 mm/帧²；0→1 mm/帧 用 50 帧 ≈0.83 s < τ=1.0 s）
    # 下降及以后：与 v2 逐字相同（v4 只改下面两处，见 K_DESC 与 RELEASE GATE）
    V_XY_DESC = 0.001
    K_DESC = 0.08            # v4：下降段横向增益 0.05 → 0.08（且改为每帧修正）
    V_Z_MAX = 0.0004
    DESCEND_FRAMES = 320
    # v4 释放前稳定闸（Chief 批）：位置 + 速度双条件，预算 200 帧
    REL_GATE_TOL = 0.003
    REL_GATE_DE = 0.00015    # 0.15 mm/帧
    REL_GATE_HOLD = 20
    REL_GATE_MAX = 200
    DWELL = 60
    RETRACT_UP_FRAMES = 180
    RETRACT_UP = 0.15
    RETRACT_BACK_FRAMES = 120
    RETRACT_BACK = 0.18
    SLIP_TOL_MM = 5.0
    SLIP_FRAMES = 10
    TARGET_Z = 1.030         # 下降目标：物体中心降到 Post2 顶面（1.000）+ 15 mm，再松爪
    LAND_Z = 1.015           # 落位判据的 z 参考 = 30 mm 方块静置在 Post2 顶面时的中心高度
                             # （= 90° 原判据 w7_2p4c_tasks.py L499 的 1.015，逐字同）
    TRANSPORT_RMS_MAX = 0.004
    POST2 = np.array([0.6, 2.0])
    DU_MAX = 0.02

    # ---- 抓取相：逐字复用 1.7 ----
    grasp_out = out / "grasp_phase"
    grasp_out.mkdir(parents=True, exist_ok=True)
    main.ARGS.grasp_output = str(grasp_out)
    main.ARGS.grasp_seed = seed
    grasp_1p7.run(c)
    gsum = json.loads((grasp_out / "summary.json").read_text(encoding="utf-8"))
    log("place_v4 seed=%d grasp pass=%s lift=%.1fmm"
        % (seed, gsum["pass_"], gsum.get("lift_min_mm", 0.0)))
    if not gsum["pass_"]:
        summary = dict(task="2.4c task place v3", seed=seed, pass_=False,
                       grasp_phase=gsum, abort=dict(reason="grasp phase failed"))
        (out / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
        return None

    # ---- 修正器（hold 跟踪，与 v2 同口径）----
    m = np.load(ARGS.w7_2p4c_model)
    q = c["leader_home"].copy()
    q[4] = math.pi / 2
    j_hold = [robot.data.joint_pos.torch[0, ids[:6]].cpu().numpy().copy()]

    def corrector_du(j_now):
        du0 = np.clip((j_hold[0] - j_now)[:6], -DU_MAX, DU_MAX)
        du0[5] = 0.0
        return du0

    rows, trace, phases = [], [], []
    arm_errs = []
    abort = None
    base_z = [None]      # descend 首帧的 (object_z − ref_z) 偏置基线（k0）

    def snap(phase):
        p = payload.data.root_pos_w.torch[0].cpu().numpy().copy()
        ref = flight.ref.copy()
        j_now = robot.data.joint_pos.torch[0, ids[:6]].cpu().numpy()
        delta_mm = 0.0 if base_z[0] is None else 1000.0 * ((p[2] - ref[2]) - base_z[0])
        eul = main.q2e(robot.data.root_quat_w.torch)[0].cpu().numpy()
        rows.append(np.r_[p, ref, j_now])
        trace.append(np.r_[p, ref, delta_mm, j_now, eul, channel.g])
        phases.append(phase)
        return p

    # 对准统计（v3 新增，写进 summary 供 Judger 复核）
    align_converged = False
    align_frames = 0
    align_frozen = 0
    align_freeze_ok = 0
    align_freeze_attempts = 0
    freeze_log = []
    align_min_err = float("inf")
    align_flips = 0
    vx_cmd = vy_cmd = 0.0

    try:
        # ---- 运输：飞行横移 0.6 m（与 v2 同）----
        start = flight.ref.copy()
        q_cmd = q.copy()
        for i in range(600):
            u = min(1.0, i / 540.0)
            u = u * u * (3 - 2 * u)
            flight.ref[:] = start
            flight.ref[0] = start[0] + u * 0.6
            j_now = robot.data.joint_pos.torch[0, ids[:6]].cpu().numpy()
            q_cmd[:6] = q_cmd[:6] + corrector_du(j_now)
            set_target(q_cmd)
            step(sample(q_cmd))
            snap("transport")
            arm_errs.append(float(np.abs(j_now - j_hold[0])[:5].max()))
        transport_rms = float(np.sqrt(np.mean(np.asarray(arm_errs) ** 2)))

        # ---- 对准：P（Kp 辨识值）+ 死区 3 mm + 梯形限速 + 首次(位置&速度)达标即冻结验 20 帧 ----
        freezing = False
        last_sgn = 0
        e = 0.0
        e_prev = None
        de = None
        for _ in range(ALIGN_MAX):
            p = payload.data.root_pos_w.torch[0].cpu().numpy().copy()
            ex, ey = POST2[0] - p[0], POST2[1] - p[1]
            e = math.hypot(ex, ey)
            if freezing:
                vx_cmd = vy_cmd = 0.0                       # 冻结 ref
            else:
                if e <= ALIGN_TOL:                          # 死区：3 mm 内不动作
                    vx_des = vy_des = 0.0
                else:
                    vx_des = float(np.clip(KP_X * ex * DT, -V_XY_MAX, V_XY_MAX))
                    vy_des = float(np.clip(KP_Y * ey * DT, -V_XY_MAX, V_XY_MAX))
                vx_cmd += float(np.clip(vx_des - vx_cmd, -A_XY_MAX, A_XY_MAX))  # 梯形
                vy_cmd += float(np.clip(vy_des - vy_cmd, -A_XY_MAX, A_XY_MAX))
                flight.ref[0] += vx_cmd
                flight.ref[1] += vy_cmd
            j_now = robot.data.joint_pos.torch[0, ids[:6]].cpu().numpy()
            q_cmd[:6] = q_cmd[:6] + corrector_du(j_now)
            set_target(q_cmd)
            step(sample(q_cmd))
            p = snap("align")
            ex, ey = p[0] - POST2[0], p[1] - POST2[1]
            e = math.hypot(ex, ey)
            de = abs(e - e_prev) if e_prev is not None else None
            e_prev = e
            align_frames += 1
            align_min_err = min(align_min_err, e)
            sgn = 1 if ex > 1e-4 else (-1 if ex < -1e-4 else 0)
            if sgn and last_sgn and sgn != last_sgn:
                align_flips += 1
            if sgn:
                last_sgn = sgn
            if freezing:
                align_frozen += 1
                if e > ALIGN_TOL:
                    # PR-4.2 逐字：冻结期内**任一帧**超差 → **立即解冻**（不数满 20 帧）
                    freeze_log.append(dict(frame=align_frames,
                                           e_mm=1000.0 * e,
                                           de_mm=1000.0 * de if de is not None else None,
                                           ok=False, unfreeze="immediate"))
                    freezing = False
                    align_frozen = 0
                    align_freeze_ok = 0
                    vx_cmd = vy_cmd = 0.0
                else:
                    align_freeze_ok += 1
                    if align_frozen >= FREEZE_FRAMES:
                        freeze_log.append(dict(frame=align_frames,
                                               e_mm=1000.0 * e,
                                               de_mm=1000.0 * de if de is not None else None,
                                               ok=True, unfreeze=None))
                        align_converged = True
                        break
            else:
                # 修订 1：首次同时满足「位置 ≤3 mm」且「速度 ≤0.5 mm/帧」→ 立即冻结 ref
                if e <= ALIGN_TOL and de is not None and de <= DE_SET:
                    freezing = True
                    align_frozen = 0
                    align_freeze_ok = 0
                    vx_cmd = vy_cmd = 0.0
                    align_freeze_attempts += 1
        if not align_converged:
            abort = dict(reason="align_timeout", align_frames=align_frames,
                         xy_err_mm=1000.0 * e,
                         min_err_mm=1000.0 * align_min_err,
                         x_sign_flips=align_flips,
                         frozen_frames=align_frozen,
                         freeze_attempts=align_freeze_attempts,
                         freeze_log=freeze_log[-6:])

        # ---- 下降：全程限幅 + 横向闭环（与 v2 逐字同）----
        descend_frames_used = 0
        if abort is None:
            p_cur = payload.data.root_pos_w.torch[0].cpu().numpy().copy()
            dz = float(p_cur[2]) - TARGET_Z
            lift_z = float(flight.ref[2])
            target_z = lift_z - dz
            for i in range(DESCEND_FRAMES):
                p = payload.data.root_pos_w.torch[0].cpu().numpy().copy()
                if base_z[0] is None:
                    base_z[0] = float(p[2] - flight.ref[2])
                flight.ref[2] += float(np.clip((target_z - flight.ref[2]) * 0.05,
                                               -V_Z_MAX, V_Z_MAX))
                if True:   # v4：横向闭环改每帧（v3 是每 5 帧），增益 0.08
                    flight.ref[0] += float(np.clip(K_DESC * (POST2[0] - p[0]),
                                                   -V_XY_DESC, V_XY_DESC))
                    flight.ref[1] += float(np.clip(K_DESC * (POST2[1] - p[1]),
                                                   -V_XY_DESC, V_XY_DESC))
                j_now = robot.data.joint_pos.torch[0, ids[:6]].cpu().numpy()
                q_cmd[:6] = q_cmd[:6] + corrector_du(j_now)
                set_target(q_cmd)
                step(sample(q_cmd))
                snap("descend")
                descend_frames_used = i + 1
                if abs(target_z - flight.ref[2]) < 1e-4:
                    break

        # ---- v4 释放前稳定闸：在下降高度上用对准段同一套 P+梯形律把物体拉向柱心 ----
        release_gate_ok = False
        release_settle_frames = 0
        release_e_mm = None
        release_de_mm = None
        if abort is None:
            gvx = gvy = 0.0
            ge_prev = None
            gde = None
            gconv = 0
            ge = float("inf")
            for _ in range(REL_GATE_MAX):
                p = payload.data.root_pos_w.torch[0].cpu().numpy().copy()
                gex, gey = POST2[0] - p[0], POST2[1] - p[1]
                if math.hypot(gex, gey) <= REL_GATE_TOL:      # 死区 3 mm
                    vdx = vdy = 0.0
                else:
                    vdx = float(np.clip(KP_X * gex * DT, -V_XY_MAX, V_XY_MAX))
                    vdy = float(np.clip(KP_Y * gey * DT, -V_XY_MAX, V_XY_MAX))
                gvx += float(np.clip(vdx - gvx, -A_XY_MAX, A_XY_MAX))   # 梯形
                gvy += float(np.clip(vdy - gvy, -A_XY_MAX, A_XY_MAX))
                flight.ref[0] += gvx
                flight.ref[1] += gvy
                j_now = robot.data.joint_pos.torch[0, ids[:6]].cpu().numpy()
                q_cmd[:6] = q_cmd[:6] + corrector_du(j_now)
                set_target(q_cmd)
                step(sample(q_cmd))
                p = snap("release_gate")
                ge = math.hypot(p[0] - POST2[0], p[1] - POST2[1])
                gde = abs(ge - ge_prev) if ge_prev is not None else None
                ge_prev = ge
                release_settle_frames += 1
                if ge <= REL_GATE_TOL and gde is not None and gde <= REL_GATE_DE:
                    gconv += 1
                    if gconv >= REL_GATE_HOLD:
                        release_gate_ok = True
                        break
                else:
                    gconv = 0
            release_e_mm = 1000.0 * ge
            release_de_mm = None if gde is None else 1000.0 * gde

        # ---- 释放：原地松爪 ----
        if abort is None:
            channel.g = channel.normalized(1.0)
            for _ in range(DWELL):
                set_target(q)
                step(sample(q))
                snap("release")

        # ---- 后撤：先垂直、再水平 ----
        if abort is None:
            z0, x0 = float(flight.ref[2]), float(flight.ref[0])
            for i in range(RETRACT_UP_FRAMES):
                flight.ref[2] = z0 + ((i + 1) / RETRACT_UP_FRAMES) * RETRACT_UP
                set_target(q)
                step(sample(q))
                snap("retract_up")
            for i in range(RETRACT_BACK_FRAMES):
                flight.ref[0] = x0 - ((i + 1) / RETRACT_BACK_FRAMES) * RETRACT_BACK
                set_target(q)
                step(sample(q))
                snap("retract_back")

        # ---- 落位验证：2 s ----
        ok_frames = 0
        if abort is None:
            for _ in range(120):
                set_target(q)
                step(sample(q))
                p = snap("verify")
                if (abs(p[0] - 0.6) <= 0.015 and abs(p[1] - 2.0) <= 0.015
                        and abs(p[2] - LAND_Z) <= 0.010):
                    ok_frames += 1
    except RuntimeError as exc:
        log("place_v4 中止: %s" % exc)
        abort = dict(reason=str(exc))
        ok_frames = 0

    # ---- (a)/(b) 判定（protocol §2.1，只看 descend 帧；与 v2 逐字同）----
    tr = np.asarray(trace) if trace else np.zeros((0, 17))
    ph = np.array(phases)
    slip_flag = "undetermined"
    if tr.size:
        dsel = tr[ph == "descend"][:, 6]
        if dsel.size:
            run_len, max_run = 0, 0
            for v in dsel:
                if v < -SLIP_TOL_MM:
                    run_len += 1
                    max_run = max(max_run, run_len)
                else:
                    run_len = 0
            if max_run >= SLIP_FRAMES:
                slip_flag = "a_early_slip"
            elif float(np.max(np.abs(dsel))) <= SLIP_TOL_MM:
                slip_flag = "b_release_offset"

    np.savez(out / "release_trace.npz", data=tr,
             columns=np.array(["obj_x", "obj_y", "obj_z", "ref_x", "ref_y", "ref_z",
                               "delta_mm", "j0", "j1", "j2", "j3", "j4", "j5",
                               "roll", "pitch", "yaw", "gripper_g"]),
             phases=ph, slip_flag=slip_flag,
             thresholds=dict(slip_tol_mm=SLIP_TOL_MM, slip_frames=SLIP_FRAMES))
    a = np.asarray(rows) if rows else np.zeros((0, 12))
    landed = ok_frames >= 119
    transport_rms = locals().get("transport_rms")
    summary = dict(
        task="2.4c task place v4 (v3 rev1 + per-frame descend xy gain .08 + release settle gate)",
        seed=seed, pass_=bool(abort is None and gsum["pass_"]
                              and transport_rms is not None
                              and transport_rms <= TRANSPORT_RMS_MAX and landed),
        grasp_phase_pass=bool(gsum["pass_"]),
        grasp_lift_mm=gsum.get("lift_min_mm"),
        transport_rms_rad=transport_rms,
        landed_on_post2=bool(landed), verify_ok_frames=int(ok_frames),
        final_obj_pos=(a[-1, :3].tolist() if a.size else None),
        align_converged=bool(align_converged), align_frames=int(align_frames),
        align_min_err_mm=(None if not math.isfinite(align_min_err)
                          else 1000.0 * align_min_err),
        align_frozen_frames=int(align_frozen), align_freeze_ok=int(align_freeze_ok),
        align_freeze_attempts=int(align_freeze_attempts),
        align_freeze_log=freeze_log,
        align_x_sign_flips=int(align_flips),
        descend_frames_used=int(descend_frames_used),
        release_gate_ok=bool(release_gate_ok),
        release_settle_frames=int(release_settle_frames),
        release_e_mm=release_e_mm, release_de_mm=release_de_mm,
        slip_flag=slip_flag,
        v3_params=dict(kp_x=KP_X, kp_y=KP_Y, align_tol_mm=1000 * ALIGN_TOL,
                       de_set_mm=1000 * DE_SET, freeze_frames=FREEZE_FRAMES,
                       conv_rule="first frame with |e|<=3mm AND |de|<=0.5mm/frame -> "
                                 "freeze ref immediately, then hold 20 frames (rev1)",
                       align_max=ALIGN_MAX, v_xy_max_mm=V_XY_MAX * 1000,
                       a_xy_max_mm=A_XY_MAX * 1000, dt=DT,
                       v_z_max_mm=V_Z_MAX * 1000, descend_frames=DESCEND_FRAMES,
                       dwell=DWELL, retract_up_m=RETRACT_UP,
                       retract_back_m=RETRACT_BACK,
                       slip_tol_mm=SLIP_TOL_MM, slip_frames=SLIP_FRAMES,
                       k_desc=K_DESC, desc_xy_every_frame=True,
                       rel_gate_tol_mm=REL_GATE_TOL * 1000,
                       rel_gate_de_mm=REL_GATE_DE * 1000,
                       rel_gate_hold=REL_GATE_HOLD, rel_gate_max=REL_GATE_MAX),
        gains_source="results/w7_2p4c_0deg/t4_id/v3_gains.json (seeds 5121/5122 sweep)",
        release_trace="release_trace.npz",
        abort=abort,
        criteria=dict(transport_rms_max=TRANSPORT_RMS_MAX, land_xy_tol_mm=15,
                      land_z_ref_m=LAND_Z, land_z_tol_mm=10, verify_s=2),
        honesty="v4 = v3 rev1 align law (P + velocity-gated freeze, immediate unfreeze) + "
                "two fixes for the v3c landing offset: per-frame descend xy loop with gain "
                "0.08, and a release settle gate (|e|<=3mm AND |de|<=0.15mm/frame for 20 "
                "frames, 200-frame budget, releases anyway and flags release_gate_ok=false "
                "if the budget expires); criteria unchanged (x/y 15 mm, z ref 1.015 as in "
                "90deg w7_2p4c_tasks.py L499, verify 2 s, transport rms <= 0.004)",
    )
    (out / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    log("place_v4 seed=%d %s landed=%s ok=%d slip=%s align=%d/%s min_err=%.2fmm "
        "flips=%d freeze=%d/%d descend=%d"
        % (seed, "PASS" if summary["pass_"] else "FAIL", landed, ok_frames, slip_flag,
           align_frames, align_converged,
           1000.0 * align_min_err if math.isfinite(align_min_err) else -1.0,
           align_flips, align_freeze_ok, FREEZE_FRAMES, descend_frames_used))
    return q
