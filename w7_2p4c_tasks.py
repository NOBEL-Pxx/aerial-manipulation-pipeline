# -*- coding: utf-8 -*-
"""w7_2p4c_tasks.py -- 2.4c 多任务套件任务模块（首期：⑥⑦⑧ 扰动恢复）

协议：results/w7_2p4c_suite/protocol.md（预注册冻结）。
- 任务（--w7-2p4c-task）：
  wind   = ⑥ 风扰恢复：t=120 突加 wind 2.0 m/s（W5 二次阻力模型，onset 版 wrap）；
  payload= ⑦ 载荷突变恢复：t=120 base_link +150 g（W5 apply_payload 同款）；
  act    = ⑧ 执行器退化恢复：t=120 起 gain 1.0→0.85（W5 dw 力矩差分注入）；
  track  = ② 跟踪 clean/randomized（randomized 档扰动在入口施加，见 run_*）；
- 双臂（--w7-2p4c-arm）：corrector = r3 确定性 z=0、60 Hz 重规划（2.4b D 臂口径）；
  baseline = 无修正器（q_cmd 保持 home，证据行）。
- 判据：扰动后窗（t≥180）关节跟踪 RMS ≤0.004 + 全程机体≤20 mm、姿态≤3°、
  δpk≤4 N、无中止；max 判据 t≥2 豁免（2.4b 口径）。
- 输出（拒绝覆盖）：summary.json + data.npz + command.json + console.log。
"""
import json
import math
import os
import sys
import time
from pathlib import Path

import numpy as np

BASE = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划"
_HOME = Path(__file__).resolve().parent
sys.path.insert(0, BASE)
from w5_domain_collect import frontal_area, apply_payload  # noqa: E402 只读复用
from w7_2p5_prior import prior_z  # noqa: E402 2.5 先验钩子（默认 off，返回全零）

SIG = 0.5
TRIAL = 360
def _regime_cfg_label(args):
    """配置标签从**运行资产**派生，取代硬编码的 "yaw90"（2026-11-08 修正）。

    背景：summary.regime 原先四处硬编码 "yaw90 + ..."，0° 资产跑出来也写 yaw90，
    被 Judger/Monitor 判为「不能当资产证据」。改为按 --follower-asset 派生。
    """
    name = (getattr(args, "follower_asset", None) or "")
    name = name.replace("\\", "/").split("/")[-1]
    if "axis_x" in name:
        return "axis_x(0deg)"
    if "yaw_m90" in name:
        return "yaw_m90(90deg legacy)"
    if "yaw_m0" in name:
        return "yaw_m0(candidate)"
    if not name:
        return "default_asset(source)"
    return name
SETTLE = 240
CHUNK = 8
FREQS = [0.2, 0.35, 0.5, 0.65, 0.8, 0.95]
DU_MAX = 0.02
MAX_EXEMPT_FRAMES = 2
ONSET_T = 120
POST_T = 180                       # 扰动后窗起点（恢复 1 s 后）
WIND_MPS = 2.0
PAYLOAD_G = 150.0
ACT_GAIN = 0.85
RHO = 1.225
CD = 1.0


def relu(x):
    return np.maximum(x, 0.0)


def mlp(W1, b1, W2, b2, x):
    x = np.asarray(x)
    if x.ndim == 1:
        x = x[:, None]
    return (W2 @ relu(W1 @ x + b1[:, None]) + b2[:, None]).squeeze()


def run(c):
    import __main__ as main
    DT, ARGS = main.DT, main.ARGS
    log = main.log
    task = ARGS.w7_2p4c_task
    if task == "place":
        return run_place(c)
    if task == "push":
        return run_push(c)
    if task == "hover":
        return run_hover(c)
    arm = ARGS.w7_2p4c_arm
    seed = ARGS.w7_2p4c_seed
    level = getattr(ARGS, "w7_2p4c_level", None)          # 档位覆写（扫档烟测用）
    wind_mps = float(level) if (task == "wind" and level) else WIND_MPS
    payload_g = float(level) if (task == "payload" and level) else PAYLOAD_G
    model_path = ARGS.w7_2p4c_model or str(
        _HOME / "results/w7_2p4_corr/models_r3.npz")
    out = Path(ARGS.w7_2p4c_output
               or str(_HOME / "results/w7_2p4c_suite/tmp"))
    out.mkdir(parents=True, exist_ok=True)
    if (out / "summary.json").exists():
        raise RuntimeError("Refusing overwrite")

    robot = c["follower"]
    flight = c["flight"]
    step = c["physics_step"]
    sample = c["source_sample"]
    set_target = c["set_leader_target"]
    ids = c["follower_ids"]
    home = c["leader_home"].copy()

    m = np.load(model_path)
    kind = str(m["kind"].item()) if "kind" in m.files else "fm"
    xmu, xsd = m["xmu"], m["xsd"]
    tmu, tsd = m["tmu"], m["tsd"]
    dmu, dsd = m["dmu"], m["dsd"]
    area = frontal_area(c["simulation"], "/World/envs/env_0/Follower")
    A_alloc = flight.allocation.numpy()
    log("2.4c task=%s arm=%s seed=%d model=%s" %
        (task, arm, seed, Path(model_path).name))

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

    rng_ref = np.random.default_rng(seed)
    phases = rng_ref.uniform(0, 2 * math.pi, 5)
    amp = float(getattr(ARGS, "w7_2p5_amp", 0.02) or 0.02)
    _fq = getattr(ARGS, "w7_2p5_freqs", None)
    freqs = (np.array([float(f) for f in str(_fq).split(",")]) if _fq
             else np.asarray(FREQS[:5]))
    ref = np.zeros((TRIAL + CHUNK, 6))
    for t in range(TRIAL + CHUNK):
        ref[t, :5] = amp * np.sin(2 * math.pi * freqs * (t * DT) + phases)
    rng_eps = np.random.default_rng(seed + 777777)

    # ---- 扰动 onset（t=ONSET_T 激活）----
    onset_applied = {"wind": False, "payload": False, "act": False}
    original_apply = flight.apply

    def wrap_wind():
        def wrapped():
            result = original_apply()
            vx = float(robot.data.root_lin_vel_w.torch[0, 0])
            v_rel = wind_mps - vx
            drag = 0.5 * RHO * CD * area * v_rel * abs(v_rel)
            robot.permanent_wrench_composer.add_forces_and_torques_index(
                forces=torch_tensor([[[drag, 0.0, 0.0]]]),
                torques=torch_tensor([[[0.0, 0.0, 0.0]]]),
                body_ids=(0,), env_ids=flight.env0, is_global=True)
            return result
        return wrapped

    def wrap_act():
        def wrapped():
            result = original_apply()
            nominal = flight.telemetry[-1][15:19].copy()
            effective = nominal * ACT_GAIN
            dw = A_alloc @ (effective - nominal)
            if abs(dw).max() > 1e-12:
                robot.permanent_wrench_composer.add_forces_and_torques_index(
                    forces=torch_tensor([[[0.0, 0.0, 0.0]]]),
                    torques=torch_tensor(np.asarray(dw[1:], dtype=np.float32)
                                         .reshape(1, 1, 3)),
                    body_ids=(0,), env_ids=flight.env0, is_global=False)
            return result
        return wrapped

    import torch
    def torch_tensor(a):
        return torch.tensor(np.asarray(a, dtype=np.float32))

    def apply_onset(t):
        if task == "wind" and t == ONSET_T and not onset_applied["wind"]:
            flight.apply = wrap_wind()
            onset_applied["wind"] = True
            log("2.4c onset wind=%.1f m/s at t=%d" % (wind_mps, t))
        if task == "payload" and t == ONSET_T and not onset_applied["payload"]:
            report = apply_payload(robot, payload_g)
            onset_applied["payload"] = True
            log("2.4c onset payload +%.0f g at t=%d: %s" % (payload_g, t, report))
        if task == "act" and t == ONSET_T and not onset_applied["act"]:
            flight.apply = wrap_act()
            onset_applied["act"] = True
            log("2.4c onset actuator gain %.2f at t=%d" % (ACT_GAIN, t))

    q_cmd = home.copy()
    thr_sums = []
    for i in range(SETTLE):
        set_target(q_cmd)
        step(sample(q_cmd))
        thr_sums.append(float(flight.telemetry[-1][15:19].sum()))
    trim = float(np.mean(thr_sums[-60:]))
    p0 = robot.data.root_pos_w.torch[0].cpu().numpy().copy()
    e0 = main.q2e(robot.data.root_quat_w.torch)[0].cpu().numpy().copy()
    j_settle = robot.data.joint_pos.torch[0, ids[:6]].cpu().numpy().copy()
    log("2.4c %s %s seed=%d settle done trim=%.4fN" % (task, arm, seed, trim))

    rows = []
    lat = []
    abort = None
    gate_frames = {"track": 0, "disturb": 0, "recover": 0}
    gate_sources = {"corrector": 0, "expert": 0}
    gate_mode = getattr(ARGS, "w7_2p4c_gate", "spec") or "spec"
    try:
        for t in range(TRIAL):
            t0 = time.perf_counter()
            apply_onset(t)
            source = arm
            phase = ("track" if t < ONSET_T
                     else ("disturb" if t < POST_T else "recover"))
            if arm == "phasegate":
                # ②⑥⑦⑧ 的臂参考是全程正弦跟踪、没有 hold 相：spec 口径下
                # tracking/approach/扰动相全部归修正器，故恒等 corrector-only；
                # recover-expert 变体只在扰动窗（ONSET..POST）交给 P 专家。
                use_expert = (gate_mode == "recover-expert"
                              and task in ("wind", "payload", "act")
                              and phase == "disturb")
                source = "pexpert" if use_expert else "corrector"
                gate_frames[phase] += 1
                gate_sources["expert" if use_expert else "corrector"] += 1
            if source == "pexpert":
                # P 反馈专家基线（Demon-A）：du = clip(tgt[0] 行) 逐帧累加
                j_now = robot.data.joint_pos.torch[0, ids[:6]].cpu().numpy()
                du0 = np.clip((j_settle + ref[t + 1])[:5] - j_now[:5],
                              -DU_MAX, DU_MAX)
                du0 = np.r_[du0, 0.0]
                q_cmd[:6] = q_cmd[:6] + du0
                lat.append(time.perf_counter() - t0)
            elif source == "corrector":
                j_now = robot.data.joint_pos.torch[0, ids[:6]].cpu().numpy()
                tgt = j_settle + ref[t + 1:t + 1 + CHUNK] - j_now
                tgt[:, 5] = 0.0
                s28 = state28()
                cond = np.concatenate([(s28 - xmu) / xsd,
                                       ((tgt.reshape(-1) - tmu) / tsd)]
                                      ).astype(np.float32)
                cond = np.clip(cond, -5.0, 5.0)
                if kind == "mse":
                    # 同容量 MSE 回归对照（Demon-B）：直接输出 du_norm
                    du_norm = mlp(m["cW1"], m["cb1"], m["cW2"], m["cb2"],
                                  np.concatenate([cond, np.zeros(48, np.float32)])
                                  ).astype(np.float32)
                else:
                    z = prior_z(ARGS, j_now, s28, tgt, float(flight.ref[2]))
                    v = mlp(m["cW1"], m["cb1"], m["cW2"], m["cb2"],
                            np.concatenate([cond, z]).astype(np.float32))
                    du_norm = z - SIG * v
                du = np.clip((du_norm * dsd + dmu).reshape(CHUNK, 6),
                             -DU_MAX, DU_MAX)
                du[:, 5] = 0.0
                q_cmd[:6] = q_cmd[:6] + du[0]
                if t < 3:
                    log("2.4c diag t=%d |cond|max=%.1f |du0|max=%.4f"
                        % (t, np.abs(cond).max(), np.abs(du[0]).max()))
                lat.append(time.perf_counter() - t0)
            # baseline 臂：q_cmd 保持 home，无修正
            set_target(q_cmd)
            step(sample(q_cmd))
            j_actual = robot.data.joint_pos.torch[0, ids[:6]].cpu().numpy().copy()
            pos = robot.data.root_pos_w.torch[0].cpu().numpy().copy()
            eul = main.q2e(robot.data.root_quat_w.torch)[0].cpu().numpy().copy()
            row = flight.telemetry[-1].copy()
            rows.append(np.r_[t * DT, j_actual, j_settle + ref[t], pos, eul, row[15:19],
                              row[19], q_cmd[:6]])
    except RuntimeError as exc:
        log("2.4c 中止: %s" % exc)
        abort = dict(reason=str(exc), t=len(rows) * DT)

    a = np.asarray(rows)
    j_act = a[:, 1:7]
    j_ref = a[:, 7:13]
    jerr = (j_act - j_ref)[:, :5]
    rms = float(np.sqrt(np.mean(jerr ** 2)))
    rms_post = float(np.sqrt(np.mean(jerr[POST_T:] ** 2)))
    mx = float(np.abs(jerr[MAX_EXEMPT_FRAMES:]).max())
    pos_dev = float(np.linalg.norm(a[:, 13:16] - p0, axis=1).max())
    att_dev = float(np.max(np.abs(a[:, 16:18] - e0[:2])) * 180 / math.pi)
    thr = a[:, 20:24].sum(axis=1)
    dpk = float(np.abs(thr - trim).max())
    sat_frames = int((a[:, 23] < 0.999).sum())
    sat_run = 0
    for s in a[:, 23] < 0.999:
        sat_run = sat_run + 1 if s else 0
        if sat_run > 60:
            break
    height_drop = float((a[:, 15] - p0[2]).min())
    if abort is None and height_drop < -0.5:
        abort = dict(reason="height drop > 0.5 m", drop_m=height_drop)
    if abort is None and sat_run > 60:
        abort = dict(reason="thrust saturation > 1 s continuous", sat_frames=sat_frames)
    lat = np.asarray(lat) * 1000 if len(lat) else np.asarray([0.0])
    # 判据对齐协议 §2：扰动后窗 rms + 全程机体/姿态/δpk + 无中止（max 只报告）
    passed = (abort is None and rms_post <= 0.004
              and pos_dev <= 0.02 and att_dev <= 3.0 and dpk <= 4.0)
    summary = dict(task="2.4c task %s (%s)" % (task, arm),
                   task_id=task, arm=arm, seed=seed,
                   model=Path(model_path).name, pass_=bool(passed),
                   joint_rms_rad=rms, joint_rms_post_rad=rms_post,
                   joint_max_rad=mx, max_exempt_frames=MAX_EXEMPT_FRAMES,
                   body_pos_dev_mm=pos_dev * 1000, attitude_dev_deg=att_dev,
                   dpk_N=dpk, sat_frames=sat_frames,
                   latency_plan_ms_p50=float(np.percentile(lat, 50)) if len(lat) else 0.0,
                   latency_plan_ms_p95=float(np.percentile(lat, 95)) if len(lat) else 0.0,
                   n_plans=int(len(lat)), abort=abort,
                   onset=dict(kind=task, t=ONSET_T,
                              wind_mps=wind_mps if task == "wind" else None,
                              payload_g=payload_g if task == "payload" else None,
                              act_gain=ACT_GAIN if task == "act" else None,
                              applied=onset_applied.get(task)),
                   criteria=dict(post_window="t>=180", joint_rms_post_max=0.004,
                                 body_dev_mm_max=20, att_deg_max=3, dpk_N_max=4,
                                 note="max is report-only for 678 tasks (protocol section 2)"),
                   regime=_regime_cfg_label(ARGS) + " + baseline010 + CoM ff + hover v3 + legacy tool tracking, 60Hz replan",
                   honesty="per-plan CPU timing; deterministic z=0; disturbance onset mid-trial")
    if arm == "phasegate":
        summary["gate"] = dict(mode=gate_mode, phase_frames=gate_frames,
                               sources=gate_sources,
                               note="②⑥⑦⑧ 无 hold 相：spec 下全部帧归修正器（恒等 corrector-only）")
    np.savez(out / "data.npz", data=a,
             columns=np.array(["t", *["j%d" % i for i in range(6)],
                               *["r%d" % i for i in range(6)],
                               "px", "py", "pz", "roll", "pitch", "yaw",
                               "u0", "u1", "u2", "u3", "scale", *["c%d" % i for i in range(6)]]))
    (out / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    log("2.4c %s %s seed=%d %s rms=%.5f rms_post=%.5f max=%.5f pos=%.2fmm "
        "att=%.2fdeg dpk=%.3fN abort=%s"
        % (task, arm, seed, "PASS" if passed else "FAIL", rms, rms_post, mx,
           pos_dev * 1000, att_dev, dpk, abort))
    return q_cmd


def run_place(c):
    """④ 放置：1.7 抓取相（逐字复用 grasp_1p7.run）→ 运输（修正器 hold 跟踪）
    → 下降 → 释放 → 后撤 → 落位验证。协议 §2 T4。"""
    import __main__ as main
    DT, ARGS = main.DT, main.ARGS
    log = main.log
    seed = ARGS.w7_2p4c_seed
    out = Path(ARGS.w7_2p4c_output
               or str(_HOME / "results/w7_2p4c_suite/tmp"))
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
    channel = c["gripper_channel"]

    # ---- 抓取相：复用 1.7 相位机（输出到 grasp_phase 子目录）----
    import grasp_1p7
    grasp_out = out / "grasp_phase"
    grasp_out.mkdir(parents=True, exist_ok=True)
    main.ARGS.grasp_output = str(grasp_out)
    main.ARGS.grasp_seed = seed
    grasp_1p7.run(c)
    gsum = json.loads((grasp_out / "summary.json").read_text(encoding="utf-8"))
    log("2.4c place seed=%d grasp phase pass=%s lift=%.1fmm"
        % (seed, gsum["pass_"], gsum.get("lift_min_mm", 0.0)))
    if not gsum["pass_"]:
        summary = dict(task="2.4c task place", seed=seed,
                       pass_=False, grasp_phase=gsum,
                       abort=dict(reason="grasp phase failed"), transport_rms=None)
        (out / "summary.json").write_text(json.dumps(summary, indent=2),
                                          encoding="utf-8")
        return None

    # ---- 修正器（hold 跟踪用）----
    m = np.load(ARGS.w7_2p4c_model or str(_HOME / "results/w7_2p4_corr/models_r3.npz"))
    xmu, xsd = m["xmu"], m["xsd"]
    tmu, tsd = m["tmu"], m["tsd"]
    dmu, dsd = m["dmu"], m["dsd"]

    def corrector_du(j_now, s28):
        # 运输相控制律（修订 6）：P 反馈 hold（与修订 4/5 采集专家同口径，
        # collector 实测 0.00015 rms）。修正器不是 hold 位形控制器：单步映射
        # 在累加形式下积分发散、在重置形式下中性平衡（诊断证据见 README）。
        err = j_hold_box[0] - j_now
        du0 = np.clip(err[:6], -DU_MAX, DU_MAX)
        du0[5] = 0.0
        return du0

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

    q = c["leader_home"].copy()
    q[4] = math.pi / 2
    j_hold_box = [robot.data.joint_pos.torch[0, ids[:6]].cpu().numpy().copy()]
    arm_errs = []
    rows = []
    tdiag = []        # 运输/下降相诊断：j_now(6) + du0(6)
    abort = None
    try:
        # ---- 运输相：飞行横移 0.6 m（x: 0 -> 0.6）----
        start = flight.ref.copy()
        start_z = float(start[2])
        q_cmd = q.copy()                     # 持久累加（60Hz P 反馈 = 积分动作）
        for i in range(600):
            u = min(1.0, i / 540.0)
            u = u * u * (3 - 2 * u)
            flight.ref[:] = start
            flight.ref[0] = start[0] + u * 0.6
            j_now = robot.data.joint_pos.torch[0, ids[:6]].cpu().numpy()
            s28 = state28()
            du0 = corrector_du(j_now, s28)
            q_cmd[:6] = q_cmd[:6] + du0
            set_target(q_cmd)
            step(sample(q_cmd))
            arm_errs.append(float(np.abs(j_now - j_hold_box[0])[:5].max()))
            eul_now = main.q2e(robot.data.root_quat_w.torch)[0].cpu().numpy()
            tdiag.append(np.r_[j_now, du0, eul_now, flight.ref[0]])
            p = payload.data.root_pos_w.torch[0].cpu().numpy().copy()
            rows.append(np.r_[p, flight.ref.copy(), j_now])
        transport_rms = float(np.sqrt(np.mean(
            np.asarray(arm_errs) ** 2)))
        # ---- 释放前对准：小增益限幅闭环（物体实测位置反馈，防振荡）----
        post2 = np.array([0.6, 2.0])
        for i in range(180):
            p = payload.data.root_pos_w.torch[0].cpu().numpy().copy()
            step_x = float(np.clip(0.05 * (post2[0] - p[0]), -0.001, 0.001))
            step_y = float(np.clip(0.05 * (post2[1] - p[1]), -0.001, 0.001))
            flight.ref[0] += step_x
            flight.ref[1] += step_y
            j_now = robot.data.joint_pos.torch[0, ids[:6]].cpu().numpy()
            du0 = corrector_du(j_now, None)
            q_cmd[:6] = q_cmd[:6] + du0
            set_target(q_cmd)
            step(sample(q_cmd))
            rows.append(np.r_[p, flight.ref.copy(), j_now])
        # ---- 下降：以物体实测 z 为准降到 Post2 顶面 +15 mm（机体系≠物体系）----
        p_cur = payload.data.root_pos_w.torch[0].cpu().numpy().copy()
        lift_z = float(flight.ref[2])
        dz = float(p_cur[2]) - 1.030          # 物体当前 z − 目标 z
        target_z = lift_z - dz
        for i in range(300):
            u = min(1.0, i / 240.0)
            u = u * u * (3 - 2 * u)
            flight.ref[2] = lift_z + u * (target_z - lift_z)
            j_now = robot.data.joint_pos.torch[0, ids[:6]].cpu().numpy()
            s28 = state28()
            du0 = corrector_du(j_now, s28)
            q_cmd[:6] = q_cmd[:6] + du0
            set_target(q_cmd)
            step(sample(q_cmd))
            arm_errs.append(float(np.abs(j_now - j_hold_box[0])[:5].max()))
            p = payload.data.root_pos_w.torch[0].cpu().numpy().copy()
            rows.append(np.r_[p, flight.ref.copy(), j_now])
        # ---- 释放 ----
        channel.g = channel.normalized(.9)
        for i in range(60):
            set_target(q)
            step(sample(q))
            p = payload.data.root_pos_w.torch[0].cpu().numpy().copy()
            rows.append(np.r_[p, flight.ref.copy(),
                              robot.data.joint_pos.torch[0, ids[:6]].cpu().numpy()])
        # ---- 后撤（先升后撤）----
        for i in range(300):
            u = min(1.0, i / 240.0)
            u = u * u * (3 - 2 * u)
            flight.ref[2] = target_z + u * 0.15
            flight.ref[0] = 0.6 * (1 - u * 0.3)
            set_target(q)
            step(sample(q))
            p = payload.data.root_pos_w.torch[0].cpu().numpy().copy()
            rows.append(np.r_[p, flight.ref.copy(),
                              robot.data.joint_pos.torch[0, ids[:6]].cpu().numpy()])
        # ---- 落位验证：2 s（120 帧）内物体中心在 Post2 顶面中心 ±15 mm ----
        ok_frames = 0
        for i in range(120):
            set_target(q)
            step(sample(q))
            p = payload.data.root_pos_w.torch[0].cpu().numpy().copy()
            rows.append(np.r_[p, flight.ref.copy(),
                              robot.data.joint_pos.torch[0, ids[:6]].cpu().numpy()])
            if abs(p[0] - 0.6) <= 0.015 and abs(p[1] - 2.0) <= 0.015 \
                    and abs(p[2] - 1.015) <= 0.010:
                ok_frames += 1
    except RuntimeError as exc:
        log("2.4c place 中止: %s" % exc)
        abort = dict(reason=str(exc))
    a = np.asarray(rows) if rows else np.zeros((0, 9))
    landed = ok_frames >= 119 if a.size else False
    passed = (abort is None and gsum["pass_"] and transport_rms <= 0.004
              and landed)
    summary = dict(task="2.4c task place", seed=seed,
                   arm=getattr(ARGS, "w7_2p4c_arm", "corrector"),
                   pass_=bool(passed), grasp_phase_pass=bool(gsum["pass_"]),
                   grasp_lift_mm=gsum.get("lift_min_mm"),
                   transport_rms_rad=transport_rms,
                   transport_rms_max_rad=float(np.max(arm_errs)) if arm_errs else None,
                   landed_on_post2=bool(landed),
                   verify_ok_frames=int(ok_frames) if a.size else 0,
                   final_obj_pos=(a[-1, :3].tolist() if a.size else None),
                   abort=abort,
                   gate=dict(mode=getattr(ARGS, "w7_2p4c_gate", "spec"),
                             phases=dict(grasp="frozen 1.7 expert",
                                         transport="expert P-hold",
                                         align="expert P-hold",
                                         descend="expert P-hold",
                                         release="frozen"),
                             note="transport/align/descend 自修订 6 起即为 P 反馈专家；"
                                  "arm=phasegate 与 corrector 同路径"),
                   criteria=dict(transport_rms_max=0.004, land_xy_tol_mm=15,
                                 land_z_tol_mm=10, verify_s=2),
                   regime=_regime_cfg_label(ARGS) + " + baseline010 + CoM ff + hover v3 + geometry_velocity + physical-grasp",
                   honesty="grasp phase = frozen 1.7 pipeline verbatim; "
                           "transport/align/descend = P-feedback hold expert (revision 6)")
    (out / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    if tdiag:
        np.savez(out / "transport_diag.npz",
                 data=np.asarray(tdiag),
                 columns=np.array([*["j%d" % i for i in range(6)],
                                   *["du%d" % i for i in range(6)],
                                   "roll", "pitch", "yaw", "ref_x"]))
    log("2.4c place seed=%d %s grasp=%s transport_rms=%.5f landed=%s ok_frames=%d"
        % (seed, "PASS" if passed else "FAIL", gsum["pass_"], transport_rms,
           landed, summary["verify_ok_frames"]))
    return q


def run_push(c):
    """⑤ 推：闭合夹爪从立方体 +x 侧进场 → 沿 +x 扫掠推移（修正器跟踪扫掠轨迹，
    接触力即扰动）→ 目标 x=+0.45（世界系，梁中心 0.3 + 0.15）。协议 §2 T5。"""
    import __main__ as main
    DT, ARGS = main.DT, main.ARGS
    log = main.log
    seed = ARGS.w7_2p4c_seed
    out = Path(ARGS.w7_2p4c_output
               or str(_HOME / "results/w7_2p4c_suite/tmp"))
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

    from grasp_1p7 import inner_surfaces, contact_torque
    from gripper_metrology import rotation, FingerMetrology
    metrology = FingerMetrology(c["simulation"].stage,
                                "/World/envs/env_0/Follower")
    finger_ids = [list(robot.body_names).index("gripper"),
                  list(robot.body_names).index("moving_jaw_so101_v1")]
    fixed = finger_ids[0]

    m = np.load(ARGS.w7_2p4c_model or str(_HOME / "results/w7_2p4_corr/models_r3.npz"))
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

    channel.closed = -.1
    channel.g = channel.normalized(0.0)              # 闭合夹爪作推面
    q = c["leader_home"].copy()
    q[4] = math.pi / 2
    rows = []
    forces = []
    abort = None
    try:
        for i in range(240):                          # 沉降（同 1.7 phase 0）
            set_target(q)
            step(sample(q))
        # ---- 进场：飞至立方体 +x 侧，指尖（内表面）贴 −x 面推点 ----
        p0 = payload.data.root_pos_w.torch[0].cpu().numpy().copy()
        pf0 = robot.data.body_pos_w.torch[0, fixed].cpu().numpy().copy()
        rf0 = rotation(robot.data.body_quat_w.torch[0, fixed].cpu().numpy())
        hits = metrology.intersections(metrology.geometry["gripper"], .08)
        inner = float(hits.max())
        # 推点锚：固定指内表面到物体 −x 面（物体中心 − 半物宽）
        local = np.array([inner + ARGS.grasp_size / 2 + .005, 0., -.08])
        offset = pf0 + rf0 @ local - robot.data.root_pos_w.torch[0].cpu().numpy()
        destination = p0 - offset
        start = flight.ref.copy()
        approach = -rf0[:, 2].copy()
        approach[2] = 0.
        approach /= np.linalg.norm(approach)
        pre = destination - .20 * approach
        high = max(float(start[2]), float(pre[2])) + .15
        for i in range(300):                          # 升
            u = min(1., i / 240.)
            u = u * u * (3 - 2 * u)
            flight.ref[:] = start
            flight.ref[2] = start[2] + u * (high - start[2])
            set_target(q)
            step(sample(q))
        high_start = flight.ref.copy()
        high_pre = pre.copy()
        high_pre[2] = high
        for i in range(900):                          # 平移
            u = min(1., i / 720.)
            u = u * u * (3 - 2 * u)
            flight.ref[:] = high_start + u * (high_pre - high_start)
            set_target(q)
            step(sample(q))
        for i in range(360):                          # 降
            u = min(1., i / 300.)
            u = u * u * (3 - 2 * u)
            flight.ref[:] = high_pre + u * (pre - high_pre)
            set_target(q)
            step(sample(q))
        # ---- 接触建立：先抬 10 mm 到物体中心高度，再 +x 小步推进（上限 0.35 m）----
        p_now = payload.data.root_pos_w.torch[0].cpu().numpy().copy()
        log("2.4c push seed=%d contact setup: obj=%s finger=%s" %
            (seed, np.round(p_now, 4).tolist(),
             np.round(robot.data.body_pos_w.torch[0, fixed].cpu().numpy(), 4).tolist()))
        flight.ref[2] += 0.010
        for i in range(30):
            set_target(q)
            step(sample(q))
        contacted = False
        for i in range(350):
            set_target(q)
            step(sample(q))
            f = float(sum(np.linalg.norm(
                s.data.normal_force_matrix_w.torch.cpu().numpy().reshape(-1, 3).sum(0))
                for s in sensors))
            p = payload.data.root_pos_w.torch[0].cpu().numpy().copy()
            rows.append(np.r_[p, f, flight.ref[0]])
            forces.append(f)
            if f > 0.05:
                contacted = True
                log("2.4c push seed=%d contact at i=%d f=%.3fN ref_x=%.3f"
                    % (seed, i, f, flight.ref[0]))
                break
            flight.ref[0] += 0.001
        if not contacted:
            raise RuntimeError("contact not established in 0.12 m")
        # ---- 扫掠推移：飞行参考沿 +x 缓慢移动，修正器 hold 跟踪 ----
        j_hold = [robot.data.joint_pos.torch[0, ids[:6]].cpu().numpy().copy()]
        sweep_start = flight.ref.copy()
        target_x = 0.45
        q_cmd = q.copy()                     # 持久累加（积分动作）
        for i in range(900):
            u = min(1.0, i / 720.0)
            u = u * u * (3 - 2 * u)
            flight.ref[0] = sweep_start[0] + u * (target_x - sweep_start[0])
            # 修正器：目标 = 保持夹爪位形（接触力作为扰动被补偿）
            j_now = robot.data.joint_pos.torch[0, ids[:6]].cpu().numpy()
            s28 = state28()
            tgt = np.zeros((8, 6))
            tgt[:, :6] = j_hold[0] - j_now
            tgt[:, 5] = 0.0
            cond = np.clip(np.concatenate(
                [(s28 - xmu) / xsd, ((tgt.reshape(-1) - tmu) / tsd)]),
                -5.0, 5.0).astype(np.float32)
            z = prior_z(ARGS, j_now, s28, tgt, float(flight.ref[2]))
            v = mlp(m["cW1"], m["cb1"], m["cW2"], m["cb2"],
                    np.concatenate([cond, z]).astype(np.float32))
            du_norm = z - SIG * v
            du = np.clip((du_norm * dsd + dmu).reshape(8, 6), -DU_MAX, DU_MAX)
            du[:, 5] = 0.0
            q_cmd[:6] = q_cmd[:6] + du[0]
            set_target(q_cmd)
            step(sample(q_cmd))
            p = payload.data.root_pos_w.torch[0].cpu().numpy().copy()
            f = float(sum(np.linalg.norm(
                s.data.normal_force_matrix_w.torch.cpu().numpy().reshape(-1, 3).sum(0))
                for s in sensors))
            rows.append(np.r_[p, f, flight.ref[0]])
            forces.append(f)
        # ---- 保持 2 s 验证 ----
        ok_frames = 0
        for i in range(120):
            set_target(q)
            step(sample(q))
            p = payload.data.root_pos_w.torch[0].cpu().numpy().copy()
            f = float(sum(np.linalg.norm(
                s.data.normal_force_matrix_w.torch.cpu().numpy().reshape(-1, 3).sum(0))
                for s in sensors))
            rows.append(np.r_[p, f, flight.ref[0]])
            forces.append(f)
            if abs(p[0] - target_x) <= 0.02 and abs(p[1] - 2.0) <= 0.03 \
                    and abs(p[2] - 1.015) <= 0.005:
                ok_frames += 1
    except RuntimeError as exc:
        log("2.4c push 中止: %s" % exc)
        abort = dict(reason=str(exc))
    a = np.asarray(rows) if rows else np.zeros((0, 5))
    f_peak = float(np.max(np.asarray(forces))) if forces else float("inf")
    ok_frames = locals().get("ok_frames", 0)
    held = ok_frames >= 119 if a.size else False
    passed = (abort is None and held and f_peak <= 4.0)
    summary = dict(task="2.4c task push", seed=seed,
                   pass_=bool(passed), contact_force_peak_N=f_peak,
                   target_x=target_x,
                   final_obj_pos=(a[-1, :3].tolist() if a.size else None),
                   verify_ok_frames=int(ok_frames) if a.size else 0,
                   abort=abort,
                   criteria=dict(x_tol_mm=20, y_tol_mm=30, z_tol_mm=5,
                                 force_peak_N_max=4, verify_s=2),
                   regime=_regime_cfg_label(ARGS) + " + baseline010 + CoM ff + hover v3 + geometry_velocity + physical-grasp",
                   honesty="closed gripper as pusher; corrector (r3 det z=0) tracks hold pose during sweep; contact force is the disturbance")
    (out / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    np.savez(out / "data.npz", data=a,
             columns=np.array(["obj_x", "obj_y", "obj_z", "contact_N", "ref_x"]))
    log("2.4c push seed=%d %s f_peak=%.3fN ok_frames=%d final=%s"
        % (seed, "PASS" if passed else "FAIL", f_peak, summary["verify_ok_frames"],
           summary["final_obj_pos"]))
    return q


def run_hover(c):
    """① 悬停稳定：臂 hold 位形 + 修正器 60Hz hold 跟踪；机体判据同 2.2 口径。
    randomized 档 = 扰动在沉降前施加（全程）：--w7-2p4c-dist wind/payload/act
    + --w7-2p4c-level。协议 §2 任务①。"""
    import __main__ as main
    DT, ARGS = main.DT, main.ARGS
    log = main.log
    seed = ARGS.w7_2p4c_seed
    arm = ARGS.w7_2p4c_arm
    dist = getattr(ARGS, "w7_2p4c_dist", None) or "none"
    level = getattr(ARGS, "w7_2p4c_level", None)
    out = Path(ARGS.w7_2p4c_output
               or str(_HOME / "results/w7_2p4c_suite/tmp"))
    out.mkdir(parents=True, exist_ok=True)
    if (out / "summary.json").exists():
        raise RuntimeError("Refusing overwrite")

    robot = c["follower"]
    flight = c["flight"]
    step = c["physics_step"]
    sample = c["source_sample"]
    set_target = c["set_leader_target"]
    ids = c["follower_ids"]
    home = c["leader_home"].copy()

    m = np.load(ARGS.w7_2p4c_model or str(_HOME / "results/w7_2p4_corr/models_r3.npz"))
    xmu, xsd = m["xmu"], m["xsd"]
    tmu, tsd = m["tmu"], m["tsd"]
    dmu, dsd = m["dmu"], m["dsd"]
    area = frontal_area(c["simulation"], "/World/envs/env_0/Follower")
    A_alloc = flight.allocation.numpy()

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

    # ---- randomized 档：扰动在沉降前施加（全程），settle 自适应 ----
    dist_report = dict(kind=dist, level=level)
    if dist == "wind":
        wind_mps = float(level) if level else 1.0
        original_apply = flight.apply

        def wrapped():
            result = original_apply()
            vx = float(robot.data.root_lin_vel_w.torch[0, 0])
            v_rel = wind_mps - vx
            drag = 0.5 * RHO * CD * area * v_rel * abs(v_rel)
            import torch
            robot.permanent_wrench_composer.add_forces_and_torques_index(
                forces=torch.tensor(np.asarray([[[drag, 0.0, 0.0]]], np.float32)),
                torques=torch.zeros(1, 1, 3, dtype=torch.float32),
                body_ids=(0,), env_ids=flight.env0, is_global=True)
            return result
        flight.apply = wrapped
        dist_report["wind_mps"] = wind_mps
    elif dist == "payload":
        payload_g = float(level) if level else 100.0
        dist_report["payload_g"] = payload_g
        apply_payload(robot, payload_g)
    elif dist == "act":
        act_gain = float(level) if level else 0.9
        original_apply = flight.apply

        def wrapped():
            result = original_apply()
            nominal = flight.telemetry[-1][15:19].copy()
            effective = nominal * act_gain
            dw = A_alloc @ (effective - nominal)
            if abs(dw).max() > 1e-12:
                import torch
                robot.permanent_wrench_composer.add_forces_and_torques_index(
                    forces=torch.zeros(1, 1, 3, dtype=torch.float32),
                    torques=torch.tensor(np.asarray(dw[1:], np.float32).reshape(1, 1, 3)),
                    body_ids=(0,), env_ids=flight.env0, is_global=False)
            return result
        flight.apply = wrapped
        dist_report["act_gain"] = act_gain
    log("2.4c hover seed=%d arm=%s dist=%s level=%s" %
        (seed, arm, dist, level))

    q_cmd = home.copy()
    thr_sums = []
    for i in range(SETTLE):
        set_target(q_cmd)
        step(sample(q_cmd))
        thr_sums.append(float(flight.telemetry[-1][15:19].sum()))
    trim = float(np.mean(thr_sums[-60:]))
    p0 = robot.data.root_pos_w.torch[0].cpu().numpy().copy()
    e0 = main.q2e(robot.data.root_quat_w.torch)[0].cpu().numpy().copy()
    j_settle = robot.data.joint_pos.torch[0, ids[:6]].cpu().numpy().copy()
    log("2.4c hover seed=%d settle done trim=%.4fN" % (seed, trim))

    rows = []
    lat = []
    abort = None
    try:
        for t in range(TRIAL):
            t0 = time.perf_counter()
            if arm == "corrector":
                j_now = robot.data.joint_pos.torch[0, ids[:6]].cpu().numpy()
                tgt = np.zeros((8, 6))
                tgt[:, :6] = j_settle - j_now
                tgt[:, 5] = 0.0
                s28 = state28()
                cond = np.clip(np.concatenate(
                    [(s28 - xmu) / xsd, ((tgt.reshape(-1) - tmu) / tsd)]),
                    -5.0, 5.0).astype(np.float32)
                z = prior_z(ARGS, j_now, s28, tgt, float(flight.ref[2]))
                v = mlp(m["cW1"], m["cb1"], m["cW2"], m["cb2"],
                        np.concatenate([cond, z]).astype(np.float32))
                du_norm = z - SIG * v
                du = np.clip((du_norm * dsd + dmu).reshape(8, 6), -DU_MAX, DU_MAX)
                du[:, 5] = 0.0
                q_cmd[:6] = q_cmd[:6] + du[0]
                lat.append(time.perf_counter() - t0)
            elif arm in ("pexpert", "phasegate"):
                # ① 是纯 hold 任务：hold 相用 P 反馈专家 du=clip(j_settle−j_now,±0.02)
                j_now = robot.data.joint_pos.torch[0, ids[:6]].cpu().numpy()
                du0 = np.clip(j_settle[:5] - j_now[:5], -DU_MAX, DU_MAX)
                q_cmd[:6] = q_cmd[:6] + np.r_[du0, 0.0]
                lat.append(time.perf_counter() - t0)
            set_target(q_cmd)
            step(sample(q_cmd))
            j_actual = robot.data.joint_pos.torch[0, ids[:6]].cpu().numpy().copy()
            pos = robot.data.root_pos_w.torch[0].cpu().numpy().copy()
            eul = main.q2e(robot.data.root_quat_w.torch)[0].cpu().numpy().copy()
            row = flight.telemetry[-1].copy()
            rows.append(np.r_[t * DT, j_actual, j_settle, pos, eul, row[15:19],
                              row[19], q_cmd[:6]])
    except RuntimeError as exc:
        log("2.4c hover 中止: %s" % exc)
        abort = dict(reason=str(exc), t=len(rows) * DT)

    a = np.asarray(rows)
    jerr = (a[:, 1:7] - a[:, 7:13])[:, :5]
    rms = float(np.sqrt(np.mean(jerr ** 2)))
    pos_dev = float(np.linalg.norm(a[:, 13:16] - p0, axis=1).max())
    att_dev = float(np.max(np.abs(a[:, 16:18] - e0[:2])) * 180 / math.pi)
    thr = a[:, 20:24].sum(axis=1)
    dpk = float(np.abs(thr - trim).max())
    sat_run = 0
    for s in a[:, 23] < 0.999:
        sat_run = sat_run + 1 if s else 0
        if sat_run > 60:
            break
    height_drop = float((a[:, 15] - p0[2]).min())
    if abort is None and height_drop < -0.5:
        abort = dict(reason="height drop > 0.5 m", drop_m=height_drop)
    if abort is None and sat_run > 60:
        abort = dict(reason="thrust saturation > 1 s continuous")
    lat = np.asarray(lat) * 1000 if len(lat) else np.asarray([0.0])
    passed = (abort is None and rms <= 0.004
              and pos_dev <= 0.02 and att_dev <= 3.0 and dpk <= 4.0)
    # honesty 文案按 arm/档位如实生成：clean 档没有随机扰动，不能沿用 randomized 文案
    if dist == "none":
        if arm in ("pexpert", "phasegate"):
            honesty = ("hold phase -> P-feedback expert (du=clip(j_hold-j_now,+/-0.02)); "
                       "clean hover has no random disturbance, seed does not enter dynamics "
                       "(reruns are one deterministic trajectory)")
        else:
            honesty = ("hold tracking via corrector (r3 det z=0); clean hover has no "
                       "random disturbance, seed does not enter dynamics")
    else:
        if arm in ("pexpert", "phasegate"):
            honesty = ("hold phase -> P-feedback expert; randomized tier disturbance applied "
                       "before settle (controller re-trims)")
        else:
            honesty = ("hold tracking via corrector (r3 det z=0); randomized tier disturbance "
                       "applied before settle (controller re-trims)")
    summary = dict(task="2.4c task hover", seed=seed, arm=arm,
                   dist=dist_report, model=Path(
                       ARGS.w7_2p4c_model or str(_HOME / "results/w7_2p4_corr/models_r3.npz")).name,
                   pass_=bool(passed),
                   arm_rms_rad=rms,
                   body_pos_dev_mm=pos_dev * 1000, attitude_dev_deg=att_dev,
                   dpk_N=dpk, abort=abort,
                   latency_plan_ms_p50=float(np.percentile(lat, 50)) if len(lat) else 0.0,
                   latency_plan_ms_p95=float(np.percentile(lat, 95)) if len(lat) else 0.0,
                   criteria=dict(arm_rms_max=0.004, body_dev_mm_max=20,
                                 att_deg_max=3, dpk_N_max=4),
                   regime=_regime_cfg_label(ARGS) + " + baseline010 + CoM ff + hover v3 + legacy tool tracking, 60Hz replan",
                   honesty=honesty)
    if arm == "phasegate":
        summary["gate"] = dict(mode=getattr(ARGS, "w7_2p4c_gate", "spec"),
                               phase_frames=dict(hold=TRIAL),
                               sources=dict(expert=TRIAL),
                               note="① 为纯 hold 任务：phasegate hold 相 = P 反馈专家")
    np.savez(out / "data.npz", data=a,
             columns=np.array(["t", *["j%d" % i for i in range(6)],
                               *["r%d" % i for i in range(6)],
                               "px", "py", "pz", "roll", "pitch", "yaw",
                               "u0", "u1", "u2", "u3", "scale", *["c%d" % i for i in range(6)]]))
    (out / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    log("2.4c hover seed=%d %s %s rms=%.5f pos=%.2fmm att=%.2fdeg dpk=%.3fN abort=%s"
        % (seed, arm, "PASS" if passed else "FAIL", rms, pos_dev * 1000,
           att_dev, dpk, abort))
    return q_cmd
