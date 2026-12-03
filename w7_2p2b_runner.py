# -*- coding: utf-8 -*-
"""w7_2p2b_runner.py -- 2.2b 三对照闭环 runner（重训修正器，悬停 + 臂轨迹跟踪）

协议：results/w7_threeway_2p2b/protocol.md（预注册冻结）。
与 2.2 runner（w7_2p2_runner.py）的唯一实质差异：
  1. 模型路径 -> results/w7_threeway_2p2b/models.npz（修正器在 2.2b 实测语料重训）；
  2. 归一化重表达：修正器 cond 与 du 空间用 2.2b 新统计（xmu/xsd/tmu/tsd/dmu/dsd）；
     冻结学习先验仍用 2.2 旧统计（pxmu/.../pdsd）入/出，输出经精确仿射
     (prior_old*pdsd+pdmu-dmu)/dsd 换入新 du 空间——物理预测逐位不变；
     因果先验 decode 输出为物理量，直接按新 dmu/dsd 入新空间；
  3. 先验的 gripper 行（48 维展平中 8 个行）在混噪前清零——gripper 不受控，
     新 dsd 的 gripper 行是 1e-6 下限，重表达会放大该行 ~2e4（protocol §7 修订 1）。
判据/指标/轨迹/执行口径逐字同 2.2 §4（不换门槛不救指标）。
"""
import json
import math
import os
import sys
import time
from pathlib import Path

import numpy as np

BASE = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划"
_HOME = Path(__file__).resolve().parent       # 不依赖 teleop 里写死的 main.BASE
sys.path.insert(0, BASE)
from w7_impulse_op_2p1 import load_operators, decode_plan  # noqa: E402

SIG = 0.5
TRIAL = 360
SETTLE = 240
CHUNK = 8
EXEC = 6
FREQS = [0.2, 0.35, 0.5, 0.65, 0.8, 0.95]
DU_MAX = 0.02
# 48 维 du 展平中 gripper（第 6 关节）行：帧 k 的行号 = k*6+5。gripper 不受控
# （参考增量恒 0、运行时 du[:,5] 强制 0），先验对 gripper 行的输出在混噪前清零
# （protocol §7 修订 1：新 dsd 对 gripper 行是 1e-6 下限，先验该行经重表达放大
#  ~2e4 会把 OOD 的 z 喂给修正器）。
GRIP_ROWS = [5, 11, 17, 23, 29, 35, 41, 47]


def relu(x):
    return np.maximum(x, 0.0)


def mlp(W1, b1, W2, b2, x):
    return W2 @ relu(W1 @ x + b1) + b2


def run(c):
    import __main__ as main
    DT, ARGS = main.DT, main.ARGS
    log = main.log
    arm = ARGS.w7_2p2b_eval_arm
    seed = ARGS.w7_2p2b_eval_seed
    out = Path(ARGS.w7_2p2b_eval_output
               or str(_HOME / "results/w7_threeway_2p2b/tmp"))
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
    label = c.get("status_label")

    # ---- 冻结算子 / 模型（2.2b：修正器重训，先验冻结）----
    if arm == "causal":
        load_operators(str(_HOME / "results/w7_impulse_op_2p1/operators.npz"))
    zmod = np.load(str(_HOME / "results/w7_threeway_2p2b/models.npz"))
    xmu, xsd = zmod["xmu"], zmod["xsd"]          # 2.2b 新统计（修正器空间）
    tmu, tsd = zmod["tmu"], zmod["tsd"]
    dmu, dsd = zmod["dmu"], zmod["dsd"]
    pxmu, pxsd = zmod["pxmu"], zmod["pxsd"]      # 2.2 旧统计（冻结先验空间）
    ptmu, ptsd = zmod["ptmu"], zmod["ptsd"]
    pdmu, pdsd = zmod["pdmu"], zmod["pdsd"]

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

    # ---- 参考轨迹（同 seed 三臂一致，确定性；以实测沉降角为基准——E2 Δ 口径）----
    rng_ref = np.random.default_rng(seed)
    phases = rng_ref.uniform(0, 2 * math.pi, 5)
    ref = np.zeros((TRIAL + CHUNK, 6))
    ref[:, 5] = 0.0          # gripper 增量为 0（运行时以 j_settle[5] 为基准）
    for t in range(TRIAL + CHUNK):
        ref[t, :5] = 0.02 * np.sin(2 * math.pi * np.asarray(FREQS[:5]) * (t * DT)
                                   + phases)
    rng_eps = np.random.default_rng(seed + 777777)     # 三臂同 ε 序列（公平）

    # ---- 沉降（臂在 home，悬停）----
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
    ctx = np.array([1., *j_settle[:5], float(flight.ref[2])])
    log("2.2b %s seed=%d settle done trim=%.4fN j_settle=%s" %
        (arm, seed, trim, np.round(j_settle, 4).tolist()))

    rows = []
    lat = []
    abort = None
    try:
        du = np.zeros((CHUNK, 6))
        for t in range(TRIAL):
            if t % EXEC == 0:
                t0 = time.perf_counter()
                j_now = robot.data.joint_pos.torch[0, ids[:6]].cpu().numpy()
                tgt = j_settle + ref[t + 1:t + 1 + CHUNK] - j_now    # [8,6] 目标进度
                tgt[:, 5] = 0.0                                      # gripper 不受控
                s28 = state28()
                cond = np.concatenate([(s28 - xmu) / xsd,
                                       ((tgt.reshape(-1) - tmu) / tsd)]
                                      ).astype(np.float32)           # 新统计（修正器）
                cond = np.clip(cond, -5.0, 5.0)        # 训练分布有效支撑（protocol §3）
                if arm == "causal":
                    prior_phys = decode_plan(ctx, tgt[:, :5], n_steps=CHUNK,
                                             du_max=DU_MAX, chans=list(range(5)))
                    prior = ((prior_phys.reshape(-1) - dmu) / dsd).astype(np.float32)
                elif arm == "learned":
                    cond_old = np.concatenate([(s28 - pxmu) / pxsd,
                                               ((tgt.reshape(-1) - ptmu) / ptsd)]
                                              ).astype(np.float32)   # 旧统计（先验）
                    cond_old = np.clip(cond_old, -5.0, 5.0)          # 与 2.2 推理同口径
                    prior_old = mlp(zmod["lW1"], zmod["lb1"], zmod["lW2"], zmod["lb2"],
                                    np.concatenate([cond_old, np.zeros(48, dtype=np.float32)])
                                    ).astype(np.float32)
                    prior_phys = prior_old * pdsd + pdmu             # 物理空间（精确）
                    prior = ((prior_phys - dmu) / dsd).astype(np.float32)   # 重表达
                else:
                    prior = np.zeros(48, dtype=np.float32)
                prior[GRIP_ROWS] = 0.0     # gripper 不受控：先验不进 gripper 行（§7 修订 1）
                eps = rng_eps.standard_normal(48).astype(np.float32)
                z = (1 - SIG) * prior + SIG * eps                    # 新标准化空间
                v = mlp(zmod["cW1"], zmod["cb1"], zmod["cW2"], zmod["cb2"],
                        np.concatenate([cond, z]))
                du_norm = z - SIG * v                                # 新标准化空间
                du = np.clip((du_norm * dsd + dmu).reshape(CHUNK, 6),  # 反标准化 + 盒约束
                             -DU_MAX, DU_MAX)
                du[:, 5] = 0.0                                        # gripper 不受控
                if t // EXEC < 3:
                    log("2.2b diag t=%d |cond|max=%.1f |v|mean=%.2f |du_norm|mean=%.2f "
                        "|du|max=%.4f" % (t, np.abs(cond).max(), np.abs(v).mean(),
                                          np.abs(du_norm).mean(), np.abs(du).max()))
                lat.append(time.perf_counter() - t0)
            q_cmd[:6] = q_cmd[:6] + du[t % EXEC]
            set_target(q_cmd)
            step(sample(q_cmd))
            j_actual = robot.data.joint_pos.torch[0, ids[:6]].cpu().numpy().copy()
            pos = robot.data.root_pos_w.torch[0].cpu().numpy().copy()
            eul = main.q2e(robot.data.root_quat_w.torch)[0].cpu().numpy().copy()
            row = flight.telemetry[-1].copy()
            rows.append(np.r_[t * DT, j_actual, j_settle + ref[t], pos, eul, row[15:19],
                              row[19], q_cmd[:6]])
            if label is not None:
                label.text = "2.2b %s | t=%.1fs" % (arm, t * DT)
    except RuntimeError as exc:
        log("2.2b 中止: %s" % exc)
        abort = dict(reason=str(exc), t=len(rows) * DT)

    a = np.asarray(rows)                        # [n, 1+6+6+3+3+4+1+6]
    j_act = a[:, 1:7]
    j_ref = a[:, 7:13]
    jerr = (j_act - j_ref)[:, :5]               # gripper 不受控，不入指标
    rms = float(np.sqrt(np.mean(jerr ** 2)))
    mx = float(np.abs(jerr).max())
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
    summary = dict(task="2.2b three-way closed loop (hover + arm trajectory tracking, retrained corrector)",
                   arm=arm, seed=seed, pass_=bool(passed),
                   joint_rms_rad=rms, joint_max_rad=mx,
                   body_pos_dev_mm=pos_dev * 1000, attitude_dev_deg=att_dev,
                   dpk_N=dpk, sat_frames=sat_frames,
                   latency_chunk_ms_p50=float(np.percentile(lat, 50)),
                   latency_chunk_ms_p95=float(np.percentile(lat, 95)),
                   n_chunks=int(len(lat)), abort=abort,
                   criteria=dict(joint_rms_max=0.004, joint_max_max=0.01,
                                 body_dev_mm_max=20, att_deg_max=3, dpk_N_max=4,
                                 abort_conditions="height drop>0.5m | saturation>1s"),
                   regime="yaw90 + baseline010 + CoM ff + hover v3 + legacy tool tracking",
                   corrector="shared noise-prior one-step flow matching, sigma=0.5, retrained on 2.2b live corpus",
                   prior="frozen (causal c2 operator / learned PriorNet from 2.2; exact affine re-expression into new du space)",
                   honesty="chunk generation CPU timing; noise arm carries sigma_r residual noise by recipe")
    np.savez(out / "data.npz", data=a,
             columns=np.array(["t", *["j%d" % i for i in range(6)],
                               *["r%d" % i for i in range(6)],
                               "px", "py", "pz", "roll", "pitch", "yaw",
                               "u0", "u1", "u2", "u3", "scale", *["c%d" % i for i in range(6)]]))
    (out / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    log("2.2b %s seed=%d %s rms=%.5f max=%.5f pos=%.2fmm att=%.2fdeg dpk=%.3fN "
        "lat_p50=%.2fms lat_p95=%.2fms abort=%s"
        % (arm, seed, "PASS" if passed else "FAIL", rms, mx, pos_dev * 1000,
           att_dev, dpk, summary["latency_chunk_ms_p50"],
           summary["latency_chunk_ms_p95"], abort))
    return q_cmd
