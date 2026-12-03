# -*- coding: utf-8 -*-
"""w7_2p4c_collect_flight.py -- 2.4c 修订 4：flight-hold DAgger 采集（r3f 前置）

协议：results/w7_2p4c_suite/protocol.md 修订 4（预注册）。
- 场景：90° 资产 + baseline010 + CoM 前馈 + hover v3 + legacy tool tracking，
  自由飞行无接触；gripper 闭合不动。
- 轨迹：settle 240 帧（臂 hold 位形 = leader_home with q4=pi/2，同 1.7 运输相），
  然后 360 帧飞行机动：ref = base + (ax·sin(w t+px), ay·sin(w t+py), 0)，
  ax/ay∈[0.2,0.6] m、w∈[0.3,0.6] rad/s 依 seed 确定性采样。
- 专家（P 反馈 hold，逐帧）：tgt[k]=j_hold−j_now，du_expert[k]=clip(tgt[k],±0.02)；
  q_cmd 逐帧累加 du_expert[0]（健康 hold 策略，伺服在环）。
- 每帧一窗：X0[28]、Tgt[8,6]、Ud[8,6]（专家标注）、meta=[frame,seed]。
- 输出（拒绝覆盖）：results/w7_2p4c_suite/flight_hold/seed_*/windows.npz
  + rollout_stats.json + command.json + console.log。
"""
import json
import math
import os
import sys
from pathlib import Path

import numpy as np

BASE = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划"
_HOME = Path(__file__).resolve().parent
sys.path.insert(0, BASE)
from w5_domain_collect import frontal_area, apply_payload  # noqa: E402 只读复用

TRIAL = 360
SETTLE = 240
CHUNK = 8
DU_MAX = 0.02


def run(c):
    import __main__ as main
    DT, ARGS = main.DT, main.ARGS
    log = main.log
    seed = ARGS.w7_2p4c_collect_seed
    dist = getattr(ARGS, "w7_2p4c_collect_dist", None) or "none"
    level = getattr(ARGS, "w7_2p4c_collect_level", None)
    out = Path(ARGS.w7_2p4c_collect_output
               or str(_HOME / "results/w7_2p4c_suite/flight_hold/tmp"))
    out.mkdir(parents=True, exist_ok=True)
    if (out / "windows.npz").exists():
        raise RuntimeError("Refusing overwrite")

    robot = c["follower"]
    flight = c["flight"]
    step = c["physics_step"]
    sample = c["source_sample"]
    set_target = c["set_leader_target"]
    ids = c["follower_ids"]
    channel = c["gripper_channel"]
    area = frontal_area(c["simulation"], "/World/envs/env_0/Follower")
    A_alloc = flight.allocation.numpy()

    rng = np.random.default_rng(seed)
    ax = float(rng.uniform(0.2, 0.6))
    ay = float(rng.uniform(0.2, 0.6))
    w = float(rng.uniform(0.3, 0.6))
    px = float(rng.uniform(0, 2 * math.pi))
    py = float(rng.uniform(0, 2 * math.pi))
    log("2.4c flight-hold seed=%d ax=%.3f ay=%.3f w=%.3f" % (seed, ax, ay, w))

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
    hold_pose = getattr(ARGS, "w7_2p4c_hold_pose", None)
    if hold_pose:
        q = np.asarray([float(x) for x in str(hold_pose).split(",")], dtype=np.float64)
        log("2.4c flight-hold seed=%d hold-pose override=%s" % (seed, np.round(q, 4).tolist()))
    channel.closed = -.1
    channel.g = channel.normalized(0.0)          # gripper 闭合不动

    # ---- 扰动稳态（r3f2，修订 5）：沉降前施加、全程 ----
    import torch

    def torch_tensor(a):
        return torch.tensor(np.asarray(a, np.float32))

    dist_report = dict(kind=dist, level=level)
    if dist == "wind":
        wind_mps = float(level) if level else 1.0
        original_apply = flight.apply

        def wrapped():
            result = original_apply()
            vx = float(robot.data.root_lin_vel_w.torch[0, 0])
            v_rel = wind_mps - vx
            drag = 0.5 * 1.225 * 1.0 * area * v_rel * abs(v_rel)
            robot.permanent_wrench_composer.add_forces_and_torques_index(
                forces=torch_tensor([[[drag, 0.0, 0.0]]]),
                torques=torch_tensor([[[0.0, 0.0, 0.0]]]),
                body_ids=(0,), env_ids=flight.env0, is_global=True)
            return result
        flight.apply = wrapped
        dist_report["wind_mps"] = wind_mps
    elif dist == "payload":
        payload_g = float(level) if level else 100.0
        apply_payload(robot, payload_g)
        dist_report["payload_g"] = payload_g
    elif dist == "act":
        act_gain = float(level) if level else 0.9
        original_apply = flight.apply

        def wrapped():
            result = original_apply()
            nominal = flight.telemetry[-1][15:19].copy()
            effective = nominal * act_gain
            dw = A_alloc @ (effective - nominal)
            if abs(dw).max() > 1e-12:
                robot.permanent_wrench_composer.add_forces_and_torques_index(
                    forces=torch_tensor([[[0.0, 0.0, 0.0]]]),
                    torques=torch_tensor(np.asarray(dw[1:], np.float32).reshape(1, 1, 3)),
                    body_ids=(0,), env_ids=flight.env0, is_global=False)
            return result
        flight.apply = wrapped
        dist_report["act_gain"] = act_gain
    log("2.4c flight-hold seed=%d dist=%s level=%s" % (seed, dist, level))

    base = flight.ref.copy()
    for i in range(SETTLE):
        set_target(q)
        step(sample(q))
    j_hold = robot.data.joint_pos.torch[0, ids[:6]].cpu().numpy().copy()
    log("2.4c flight-hold seed=%d settle done j_hold=%s"
        % (seed, np.round(j_hold, 4).tolist()))

    X0, Tgt, Ud, meta, errs = [], [], [], [], []
    try:
        q_cmd = q.copy()
        for t in range(TRIAL):
            if dist == "none":
                flight.ref[0] = base[0] + ax * math.sin(w * t * DT + px)
                flight.ref[1] = base[1] + ay * math.sin(w * t * DT + py)
            j_now = robot.data.joint_pos.torch[0, ids[:6]].cpu().numpy()
            s28 = state28()
            tgt = np.zeros((CHUNK, 6))
            tgt[:, :6] = j_hold - j_now
            tgt[:, 5] = 0.0
            ud = np.clip(tgt, -DU_MAX, DU_MAX)
            ud[:, 5] = 0.0
            X0.append(s28)
            Tgt.append(tgt)
            Ud.append(ud)
            meta.append([t, seed])
            errs.append(float(np.abs(j_now - j_hold)[:5].max()))
            q_cmd[:6] = q_cmd[:6] + ud[0]
            set_target(q_cmd)
            step(sample(q_cmd))
    except RuntimeError as exc:
        log("2.4c flight-hold 中止: %s" % exc)

    rms = float(np.sqrt(np.mean(np.asarray(errs) ** 2))) if errs else None
    stats = dict(task="2.4c flight-hold rollout (P-feedback hold expert)",
                 seed=seed, n_windows=len(X0), dist=dist_report,
                 traj=dict(ax=ax, ay=ay, w=w, px=px, py=py),
                 arm_rms_rad=rms, j_hold=j_hold.tolist())
    np.savez(out / "windows.npz",
             X0=np.asarray(X0, dtype=np.float64),
             Tgt=np.asarray(Tgt, dtype=np.float64),
             Ud=np.asarray(Ud, dtype=np.float64),
             meta=np.asarray(meta, dtype=np.int64))
    (out / "rollout_stats.json").write_text(json.dumps(stats, indent=2),
                                            encoding="utf-8")
    log("2.4c flight-hold seed=%d windows=%d rms=%.5f"
        % (seed, len(X0), rms if rms is not None else -1))
    return q_cmd
