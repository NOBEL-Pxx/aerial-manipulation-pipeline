# -*- coding: utf-8 -*-
"""w7_2p4b_eval.py -- 2.4b 评测 runner（60 Hz 在线重规划，r3 修正器 ā=0）

协议：results/w7_2p4b_60hz/protocol.md（预注册冻结）。
- 与 2.4 eval 的唯一实质差异：每帧重规划（每帧重建 cond、推 8 帧窗口、只执行
  du[0]）；max 判据 t≥2 帧评估（t=0 瞬态豁免，protocol §3.2 reason）。
- 模型：--w7-2p4b-eval-model（默认 models_r3.npz）；恢复诊断 --w7-2p4b-inject。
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

SIG = 0.5
TRIAL = 360
SETTLE = 240
CHUNK = 8
FREQS = [0.2, 0.35, 0.5, 0.65, 0.8, 0.95]
DU_MAX = 0.02
MAX_EXEMPT_FRAMES = 2        # t<2 瞬态豁免（protocol §3.2）
INJECT_T = 180
INJECT_JOINTS = [1, 3]
INJECT_AMT = 0.03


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
    seed = ARGS.w7_2p4b_eval_seed
    model_path = ARGS.w7_2p4b_eval_model or str(
        _HOME / "results/w7_2p4_corr/models_r3.npz")
    arm = getattr(ARGS, "w7_2p4b_arm", None) or "det"
    inject = bool(ARGS.w7_2p4b_inject)
    out = Path(ARGS.w7_2p4b_eval_output
               or str(_HOME / "results/w7_2p4b_60hz/tmp"))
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
    xmu, xsd = m["xmu"], m["xsd"]
    tmu, tsd = m["tmu"], m["tsd"]
    dmu, dsd = m["dmu"], m["dsd"]
    log("2.4b eval seed=%d model=%s arm=%s inject=%s" %
        (seed, Path(model_path).name, arm, inject))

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
    ref = np.zeros((TRIAL + CHUNK, 6))
    for t in range(TRIAL + CHUNK):
        ref[t, :5] = 0.02 * np.sin(2 * math.pi * np.asarray(FREQS[:5]) * (t * DT)
                                   + phases)
    rng_eps = np.random.default_rng(seed + 777777)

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
    if hasattr(flight, "rebase"):
        # 图耦合前馈臂：settle 后重锚定一次 q0/com0（相当于任务起点上电标定）
        flight.rebase()
        log("2.4b eval: graph_ff rebase at trial start")
    log("2.4b eval seed=%d settle done trim=%.4fN j_settle=%s" %
        (seed, trim, np.round(j_settle, 4).tolist()))

    rows = []
    lat = []
    abort = None
    injected = False
    try:
        for t in range(TRIAL):
            t0 = time.perf_counter()
            j_now = robot.data.joint_pos.torch[0, ids[:6]].cpu().numpy()
            tgt = j_settle + ref[t + 1:t + 1 + CHUNK] - j_now
            tgt[:, 5] = 0.0
            s28 = state28()
            cond = np.concatenate([(s28 - xmu) / xsd,
                                   ((tgt.reshape(-1) - tmu) / tsd)]
                                  ).astype(np.float32)
            cond = np.clip(cond, -5.0, 5.0)
            eps = rng_eps.standard_normal(48).astype(np.float32)
            z = SIG * eps if arm == "stoch" else np.zeros(48, np.float32)
            v = mlp(m["cW1"], m["cb1"], m["cW2"], m["cb2"],
                    np.concatenate([cond, z]).astype(np.float32))
            du_norm = z - SIG * v
            du = np.clip((du_norm * dsd + dmu).reshape(CHUNK, 6),
                         -DU_MAX, DU_MAX)
            du[:, 5] = 0.0
            if t < 3:
                log("2.4b diag t=%d |cond|max=%.1f |v|mean=%.2f |du0|max=%.4f"
                    % (t, np.abs(cond).max(), np.abs(v).mean(),
                       np.abs(du[0]).max()))
            lat.append(time.perf_counter() - t0)
            if inject and t == INJECT_T and not injected:
                q_cmd[INJECT_JOINTS] += INJECT_AMT
                injected = True
                log("2.4b inject t=%d joints=%s +%.3f" % (t, INJECT_JOINTS, INJECT_AMT))
            q_cmd[:6] = q_cmd[:6] + du[0]
            set_target(q_cmd)
            step(sample(q_cmd))
            j_actual = robot.data.joint_pos.torch[0, ids[:6]].cpu().numpy().copy()
            pos = robot.data.root_pos_w.torch[0].cpu().numpy().copy()
            eul = main.q2e(robot.data.root_quat_w.torch)[0].cpu().numpy().copy()
            row = flight.telemetry[-1].copy()
            rows.append(np.r_[t * DT, j_actual, j_settle + ref[t], pos, eul, row[15:19],
                              row[19], q_cmd[:6]])
    except RuntimeError as exc:
        log("2.4b eval 中止: %s" % exc)
        abort = dict(reason=str(exc), t=len(rows) * DT)

    a = np.asarray(rows)
    j_act = a[:, 1:7]
    j_ref = a[:, 7:13]
    jerr = (j_act - j_ref)[:, :5]
    rms = float(np.sqrt(np.mean(jerr ** 2)))
    mx_full = float(np.abs(jerr).max())
    mx = float(np.abs(jerr[MAX_EXEMPT_FRAMES:]).max())      # t>=2（瞬态豁免）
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
    lat = np.asarray(lat) * 1000 if lat else np.asarray([0.0])
    passed = (abort is None and rms <= 0.004 and mx <= 0.01
              and pos_dev <= 0.02 and att_dev <= 3.0 and dpk <= 4.0)
    summary = dict(task="2.4b 60Hz online replan eval (r3 corrector)",
                   model=Path(model_path).name, seed=seed, arm=arm, inject=inject,
                   pass_=bool(passed),
                   joint_rms_rad=rms, joint_max_rad=mx,
                   joint_max_rad_full=mx_full,
                   max_exempt_frames=MAX_EXEMPT_FRAMES,
                   body_pos_dev_mm=pos_dev * 1000, attitude_dev_deg=att_dev,
                   dpk_N=dpk, sat_frames=sat_frames,
                   latency_plan_ms_p50=float(np.percentile(lat, 50)),
                   latency_plan_ms_p95=float(np.percentile(lat, 95)),
                   n_plans=int(len(lat)), abort=abort,
                   criteria=dict(joint_rms_max=0.004, joint_max_max=0.01,
                                 body_dev_mm_max=20, att_deg_max=3, dpk_N_max=4,
                                 max_evaluated="t>=2 frames (t0 transient exemption)",
                                 abort_conditions="height drop>0.5m | saturation>1s"),
                   regime="yaw90 + baseline010 + CoM ff + hover v3 + legacy tool tracking, 60Hz replan",
                   honesty="per-plan CPU timing; 60Hz frame budget 16.7ms; noise prior a=0")
    if inject and injected:
        jerr_inj = np.abs(jerr[INJECT_T:])
        peak = float(jerr_inj.max())
        rec = None
        for t in range(INJECT_T, len(jerr) - 30):
            if np.abs(jerr[t, :]).max() <= 0.004 \
                    and np.abs(jerr[t:t + 30, :]).max() <= 0.01:
                rec = t - INJECT_T
                break
        summary["recovery"] = dict(peak_error_rad=peak,
                                   recover_frames=rec,
                                   definition="first t>=180 with |err|<=0.004 all joints "
                                             "and max|err|<=0.01 over next 30 frames")
        log("2.4b inject diag: peak=%.4f recover_frames=%s" % (peak, rec))
    np.savez(out / "data.npz", data=a,
             columns=np.array(["t", *["j%d" % i for i in range(6)],
                               *["r%d" % i for i in range(6)],
                               "px", "py", "pz", "roll", "pitch", "yaw",
                               "u0", "u1", "u2", "u3", "scale", *["c%d" % i for i in range(6)]]))
    (out / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    log("2.4b eval seed=%d %s rms=%.5f max(t>=2)=%.5f max_full=%.5f pos=%.2fmm "
        "att=%.2fdeg dpk=%.3fN lat_p50=%.2fms lat_p95=%.2fms abort=%s"
        % (seed, "PASS" if passed else "FAIL", rms, mx, mx_full, pos_dev * 1000,
           att_dev, dpk, summary["latency_plan_ms_p50"],
           summary["latency_plan_ms_p95"], abort))
    return q_cmd
