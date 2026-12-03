# -*- coding: utf-8 -*-
"""t4_ident_task.py -- ④ v3 对准律小信号辨识任务（teleop --t4-ident 入口）

protocol: results/w7_2p4c_0deg/t4_id/protocol.md §阶段 B。
流程（只记数、不改任何判据、不动 v2/v3 控制律）：
  1. 1.7 抓取相（复用 grasp_1p7，A 配置 close .85/depth .08，由调用方 flags 决定）
  2. 固定 hold（q=grasp_q，每帧 set_target）
  3. 激励：ref_x / ref_y 正弦扫频 [0.15,0.3,0.6,1.0] Hz × ±10 mm × 6 周期 + 阶跃 ±30 mm
  4. 逐帧记：t, axis, freq, ref_x/y, uav_x/y/z, obj_x/y/z, obj_vx/vy → npz
输出（拒绝覆盖）：ident_trace.npz + summary.json + command.json + console.log。
"""
import json
import math
from pathlib import Path

import numpy as np

BASE = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划"
DT = 1.0 / 60.0
FREQS = [0.15, 0.3, 0.6, 1.0]
X_AMPS = [0.01, 0.03]        # 修订 3：x ±10 mm 基准 + ±30 mm 线性检查
Y_AMPS = [0.03, 0.05]        # 修订 3：y ±30 mm + ±50 mm 线性检查
CYCLES = 6
STEP_AMP = 0.03
SETTLE = 120


def run(c):
    import __main__ as main
    ARGS = main.ARGS
    log = main.log
    out = Path(ARGS.t4_ident_output or str(Path(BASE) / "results/w7_2p4c_0deg/t4_id/stageB/tmp"))
    out.mkdir(parents=True, exist_ok=True)
    if (out / "summary.json").exists():
        raise RuntimeError("Refusing overwrite")

    robot = c["follower"]
    flight = c["flight"]
    step = c["physics_step"]
    sample = c["source_sample"]
    set_target = c["set_leader_target"]
    payload = c["scene"]["payload"]

    # ---- 1. 抓取相（复用 1.7，A 配置由调用方 flags）----
    from grasp_1p7 import run as grasp_run
    grasp_q = grasp_run(c)          # c 即 teleop 调用处 locals() 快照（含 follower/scene/flight）
    log("t4_ident seed=%d grasp done" % ARGS.t4_ident_seed)

    def hold(frames):
        for _ in range(frames):
            set_target(grasp_q)
            step(sample(grasp_q))

    rows = []

    def rec(axis, freq, amp, t):
        p = payload.data.root_pos_w.torch[0].cpu().numpy()
        v = payload.data.root_lin_vel_w.torch[0].cpu().numpy()
        u = robot.data.root_pos_w.torch[0].cpu().numpy()
        rows.append(np.r_[t, 0.0 if axis == "x" else 1.0, freq, amp,
                          flight.ref[0], flight.ref[1], u, p[:3], v[:2]])

    hold(300)                       # 抓取后稳定
    base = flight.ref.copy()
    # ---- 2. 正弦扫频（修订 3：分幅值组）----
    for axis, idx in (("x", 0), ("y", 1)):
        for amp in (X_AMPS if axis == "x" else Y_AMPS):
            for f in FREQS:
                n = int(round(CYCLES / f / DT))
                for i in range(n):
                    t = i * DT
                    flight.ref[idx] = base[idx] + amp * math.sin(2 * math.pi * f * t)
                    set_target(grasp_q)
                    step(sample(grasp_q))
                    rec(axis, f, amp, t)
                flight.ref[idx] = base[idx]
                hold(SETTLE)
    # ---- 3. 阶跃 ----
    for axis, idx in (("x", 0), ("y", 1)):
        for sgn in (1.0, -1.0):
            flight.ref[idx] = base[idx] + sgn * STEP_AMP
            for i in range(300):
                set_target(grasp_q)
                step(sample(grasp_q))
                rec(axis, 0.0, 0.0, i * DT)
            flight.ref[idx] = base[idx]
            hold(SETTLE)
    a = np.asarray(rows)
    np.savez(out / "ident_trace.npz", data=a,
             columns=np.array(["t_s", "axis", "freq_hz", "amp_m", "ref_x", "ref_y",
                               "uav_x", "uav_y", "uav_z",
                               "obj_x", "obj_y", "obj_z", "obj_vx", "obj_vy"]))
    summary = dict(task="t4 v3 align-law small-signal identification",
                   seed=ARGS.t4_ident_seed, n_frames=int(a.shape[0]),
                   freqs=FREQS, x_amps_m=X_AMPS, y_amps_m=Y_AMPS,
                   step_amp_m=STEP_AMP, cycles=CYCLES,
                   axis_encoding="0=x, 1=y",
                   asset="axis_x 0deg", hold="q=grasp_q fixed (arm position hold)",
                   honesty="flight-ref excitation only; no criterion change; "
                           "corrector NOT in loop during ident")
    (out / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    log("t4_ident seed=%d frames=%d DONE" % (ARGS.t4_ident_seed, a.shape[0]))
    return grasp_q
