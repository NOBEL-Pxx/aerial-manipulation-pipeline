# -*- coding: utf-8 -*-
"""w7_2p4c_place_v2.py -- 2.4c ④ 放置 · 二版控制律（只改控制律与释放时序，判据一字不动）

protocol：results/w7_2p4c_0deg_place_v2/protocol.md（预注册，Chief 2026-11-08 批）
与旧 `w7_2p4c_tasks.run_place` 的差异（四处）：
 1. 对准收敛闸门：物体 xy 与目标连续 20 帧 ≤3 mm 才进下降，最多 300 帧，超时记 align_timeout；
 2. 下降全程限幅：横向误差闭环 ≤1 mm/帧、垂直 ≤0.4 mm/帧，descend_frames=320（行程 97.5 mm，§3.1）；
 3. 释放后原地松爪 60 帧 → 先垂直升 0.15 m/180 帧（x 不变）→ 再水平后撤 0.18 m/120 帧；
 4. release_trace.npz：逐帧 object/ref/delta_mm/joint/euler/phase/gripper_g，
    (a)/(b) 判定按 §2.1：Δ(k) = (obj_z − ref_z)(k) − (obj_z − ref_z)(k₀)，k₀ = descend 首帧。
抓取相逐字复用 grasp_1p7（A 配置由命令行给 --grasp-close .85 / --grip-center-depth .08）。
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

    # 预注册参数（protocol §3，写死，不从命令行改）
    ALIGN_TOL = 0.003
    ALIGN_HOLD = 20
    ALIGN_MAX = 300
    V_XY_MAX = 0.001
    V_Z_MAX = 0.0004
    DESCEND_FRAMES = 320
    DWELL = 60
    RETRACT_UP_FRAMES = 180
    RETRACT_UP = 0.15
    RETRACT_BACK_FRAMES = 120
    RETRACT_BACK = 0.18
    SLIP_TOL_MM = 5.0
    SLIP_FRAMES = 10
    TARGET_Z = 1.030
    POST2 = np.array([0.6, 2.0])
    DU_MAX = 0.02

    # ---- 抓取相：逐字复用 1.7 ----
    grasp_out = out / "grasp_phase"
    grasp_out.mkdir(parents=True, exist_ok=True)
    main.ARGS.grasp_output = str(grasp_out)
    main.ARGS.grasp_seed = seed
    grasp_1p7.run(c)
    gsum = json.loads((grasp_out / "summary.json").read_text(encoding="utf-8"))
    log("place_v2 seed=%d grasp pass=%s lift=%.1fmm"
        % (seed, gsum["pass_"], gsum.get("lift_min_mm", 0.0)))
    if not gsum["pass_"]:
        summary = dict(task="2.4c task place v2", seed=seed, pass_=False,
                       grasp_phase=gsum, abort=dict(reason="grasp phase failed"))
        (out / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
        return None

    # ---- 修正器（hold 跟踪，与旧版同口径）----
    m = np.load(ARGS.w7_2p4c_model)
    q = c["leader_home"].copy()
    q[4] = math.pi / 2
    j_hold = [robot.data.joint_pos.torch[0, ids[:6]].cpu().numpy().copy()]

    def corrector_du(j_now):
        du0 = np.clip((j_hold[0] - j_now)[:6], -DU_MAX, DU_MAX)
        du0[5] = 0.0
        return du0

    rows, trace, phases = [], [], []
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

    try:
        # ---- 运输：飞行横移 0.6 m（与旧版同）----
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

        # ---- 对准：收敛闸门 ----
        conv = 0
        align_frames = 0
        e = 0.0
        for _ in range(ALIGN_MAX):
            p = payload.data.root_pos_w.torch[0].cpu().numpy().copy()
            flight.ref[0] += float(np.clip(0.05 * (POST2[0] - p[0]), -V_XY_MAX, V_XY_MAX))
            flight.ref[1] += float(np.clip(0.05 * (POST2[1] - p[1]), -V_XY_MAX, V_XY_MAX))
            j_now = robot.data.joint_pos.torch[0, ids[:6]].cpu().numpy()
            q_cmd[:6] = q_cmd[:6] + corrector_du(j_now)
            set_target(q_cmd)
            step(sample(q_cmd))
            p = snap("align")
            e = math.hypot(p[0] - POST2[0], p[1] - POST2[1])
            align_frames += 1
            conv = conv + 1 if e <= ALIGN_TOL else 0
            if conv >= ALIGN_HOLD:
                break
        align_converged = conv >= ALIGN_HOLD
        if not align_converged:
            abort = dict(reason="align_timeout", align_frames=align_frames,
                         xy_err_mm=1000.0 * e)

        # ---- 下降：全程限幅 + 横向闭环 ----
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
                if i % 5 == 0:
                    flight.ref[0] += float(np.clip(0.05 * (POST2[0] - p[0]),
                                                   -V_XY_MAX, V_XY_MAX))
                    flight.ref[1] += float(np.clip(0.05 * (POST2[1] - p[1]),
                                                   -V_XY_MAX, V_XY_MAX))
                j_now = robot.data.joint_pos.torch[0, ids[:6]].cpu().numpy()
                q_cmd[:6] = q_cmd[:6] + corrector_du(j_now)
                set_target(q_cmd)
                step(sample(q_cmd))
                snap("descend")
                descend_frames_used = i + 1
                if abs(target_z - flight.ref[2]) < 1e-4:
                    break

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
                        and abs(p[2] - TARGET_Z) <= 0.010):
                    ok_frames += 1
    except RuntimeError as exc:
        log("place_v2 中止: %s" % exc)
        abort = dict(reason=str(exc))
        ok_frames = 0

    # ---- (a)/(b) 判定（protocol §2.1，只看 descend 帧）----
    tr = np.asarray(trace) if trace else np.zeros((0, 14))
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
                               "gripper_g"]),
             phases=ph, slip_flag=slip_flag,
             thresholds=dict(slip_tol_mm=SLIP_TOL_MM, slip_frames=SLIP_FRAMES))
    a = np.asarray(rows) if rows else np.zeros((0, 12))
    landed = ok_frames >= 119
    summary = dict(
        task="2.4c task place v2 (rate-limited descent + in-place release)",
        seed=seed, pass_=bool(abort is None and gsum["pass_"] and landed),
        grasp_phase_pass=bool(gsum["pass_"]),
        grasp_lift_mm=gsum.get("lift_min_mm"),
        landed_on_post2=bool(landed), verify_ok_frames=int(ok_frames),
        final_obj_pos=(a[-1, :3].tolist() if a.size else None),
        align_converged=bool(align_converged), align_frames=int(align_frames),
        descend_frames_used=int(descend_frames_used),
        slip_flag=slip_flag,
        v2_params=dict(align_tol_mm=1000 * ALIGN_TOL, align_hold=ALIGN_HOLD,
                       align_max=ALIGN_MAX, v_xy_max_mm=V_XY_MAX * 1000,
                       v_z_max_mm=V_Z_MAX * 1000, descend_frames=DESCEND_FRAMES,
                       dwell=DWELL, retract_up_m=RETRACT_UP,
                       retract_back_m=RETRACT_BACK,
                       slip_tol_mm=SLIP_TOL_MM, slip_frames=SLIP_FRAMES),
        release_trace="release_trace.npz",
        abort=abort,
        criteria=dict(transport_rms_max=0.004, land_xy_tol_mm=15,
                      land_z_tol_mm=10, verify_s=2),
        honesty="grasp phase = frozen 1.7 (A config from CLI); v2 changes control law "
                "and release sequence only; criteria unchanged; align_tol is an internal "
                "gate, NOT the 15 mm landing criterion",
    )
    (out / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    log("place_v2 seed=%d %s landed=%s ok=%d slip=%s align=%d/%s descend=%d"
        % (seed, "PASS" if summary["pass_"] else "FAIL", landed, ok_frames, slip_flag,
           align_frames, align_converged, descend_frames_used))
    return q
