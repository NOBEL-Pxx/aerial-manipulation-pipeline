# -*- coding: utf-8 -*-
"""w7_2p4_collect.py -- 2.4 DAgger rollout 采集器（修正器在环 + 专家重标注）

协议：results/w7_2p4_corr/protocol.md（预注册冻结）。
- 工况：90° 资产 + baseline010 + CoM 前馈 + hover v3 + legacy tool tracking
  （E2 同 flags）；dt=1/60；gripper 不受控。
- 策略：当前轮修正器在环（噪声先验 ā=0 → z=σ_r·ε），10 Hz 重规划（8 帧块取 6 帧），
  模型与统计来自 --w7-2p4-collect-model（当轮 models_r{k-1}.npz）。
- 每重规划帧记一窗：X0=28ch 步前状态、Tgt=[8,6] 目标进度、Ud=[8,6] 健康 policy
  专家 du 开环窗（重标注）、applied=[8,6] 模型实际输出（留档诊断）、meta=[frame,seed]。
- 输出（拒绝覆盖）：windows.npz + rollout_stats.json（本 trial 跟踪 RMS 等）
  + command.json + console.log。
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

SIG = 0.5
TRIAL = 360
SETTLE = 240
CHUNK = 8
EXEC = 6
FREQS = [0.2, 0.35, 0.5, 0.65, 0.8, 0.95]
DU_MAX = 0.02
GRIP_ROWS = [5, 11, 17, 23, 29, 35, 41, 47]


def relu(x):
    return np.maximum(x, 0.0)


def mlp(W1, b1, W2, b2, x):
    """列向量口径：x [d] -> [out]；x [d, n] -> [out, n]。"""
    x = np.asarray(x)
    if x.ndim == 1:
        x = x[:, None]
    return (W2 @ relu(W1 @ x + b1[:, None]) + b2[:, None]).squeeze()


def run(c):
    import __main__ as main
    DT, ARGS = main.DT, main.ARGS
    log = main.log
    seed = ARGS.w7_2p4_collect_seed
    model_path = ARGS.w7_2p4_collect_model or str(
        _HOME / "results/w7_threeway_2p2b/models.npz")
    mode = getattr(ARGS, "w7_2p4_collect_mode", None) or "corrector"
    out = Path(ARGS.w7_2p4_collect_output
               or str(_HOME / "results/w7_2p4_corr/rollout/tmp"))
    out.mkdir(parents=True, exist_ok=True)
    if (out / "windows.npz").exists():
        raise RuntimeError("Refusing overwrite")

    robot = c["follower"]
    flight = c["flight"]
    step = c["physics_step"]
    sample = c["source_sample"]
    set_target = c["set_leader_target"]
    ids = c["follower_ids"]
    home = c["leader_home"].copy()

    # ---- 当前轮模型 ----
    m = np.load(model_path)
    xmu, xsd = m["xmu"], m["xsd"]
    tmu, tsd = m["tmu"], m["tsd"]
    dmu, dsd = m["dmu"], m["dsd"]
    log("2.4 collect seed=%d model=%s mode=%s" %
        (seed, Path(model_path).name, mode))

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

    # ---- 参考轨迹（同 2.2/2.2b 族，相位依 seed 确定性）----
    rng_ref = np.random.default_rng(seed)
    phases = rng_ref.uniform(0, 2 * math.pi, 5)
    ref = np.zeros((TRIAL + CHUNK, 6))
    for t in range(TRIAL + CHUNK):
        ref[t, :5] = 0.02 * np.sin(2 * math.pi * np.asarray(FREQS[:5]) * (t * DT)
                                   + phases)
    rng_eps = np.random.default_rng(seed + 777777)

    # ---- 沉降 ----
    q_cmd = home.copy()
    for i in range(SETTLE):
        set_target(q_cmd)
        step(sample(q_cmd))
    j_settle = robot.data.joint_pos.torch[0, ids[:6]].cpu().numpy().copy()
    log("2.4 collect seed=%d settle done j_settle=%s" %
        (seed, np.round(j_settle, 4).tolist()))

    X0, Tgt, Ud, App, meta, rows = [], [], [], [], [], []
    plan_every = 1 if mode == "corrector-60hz" else EXEC
    try:
        du = np.zeros((CHUNK, 6))
        for t in range(TRIAL):
            if t % plan_every == 0:
                j_now = robot.data.joint_pos.torch[0, ids[:6]].cpu().numpy()
                s28 = state28()
                tgt = (j_settle + ref[t + 1:t + 1 + CHUNK]) - j_now
                tgt[:, 5] = 0.0
                # 专家重标注（健康 policy，同 2.2b 语料口径）
                ud = np.zeros((CHUNK, 6))
                for k in range(CHUNK):
                    ud[k, :5] = np.clip((j_settle + ref[t + k + 1])[:5] - j_now[:5],
                                        -DU_MAX, DU_MAX)
                ud[:, 5] = 0.0
                # 修正器推理（噪声先验 ā=0；corrector-det = 确定性 z=0）
                cond = np.concatenate([(s28 - xmu) / xsd,
                                       ((tgt.reshape(-1) - tmu) / tsd)]
                                      ).astype(np.float32)
                cond = np.clip(cond, -5.0, 5.0)
                if mode == "healthy10hz":
                    du = ud.copy()                              # 专家窗口直接执行
                else:
                    eps = rng_eps.standard_normal(48).astype(np.float32)
                    z = SIG * eps if mode in ("corrector", "corrector-60hz") \
                        else np.zeros(48, np.float32)
                    v = mlp(m["cW1"], m["cb1"], m["cW2"], m["cb2"],
                            np.concatenate([cond, z]).astype(np.float32))
                    du_norm = z - SIG * v
                    du = np.clip((du_norm * dsd + dmu).reshape(CHUNK, 6),
                                 -DU_MAX, DU_MAX)
                    du[:, 5] = 0.0
                X0.append(s28)
                Tgt.append(tgt)
                Ud.append(ud)
                App.append(du.copy())
                meta.append([t, seed])
            q_cmd[:6] = q_cmd[:6] + (du[0] if plan_every == 1 else du[t % EXEC])
            set_target(q_cmd)
            step(sample(q_cmd))
            j_actual = robot.data.joint_pos.torch[0, ids[:6]].cpu().numpy().copy()
            pos = robot.data.root_pos_w.torch[0].cpu().numpy().copy()
            row = flight.telemetry[-1].copy()
            rows.append(np.r_[t * DT, j_actual, j_settle + ref[t], pos, row[15:19]])
    except RuntimeError as exc:
        log("2.4 collect 中止: %s" % exc)

    a = np.asarray(rows)                        # [n, 1+6+6+3+4]
    jerr = (a[:, 1:7] - a[:, 7:13])[:, :5]      # gripper 不入指标
    rms = float(np.sqrt(np.mean(jerr ** 2)))
    stats = dict(task="2.4 DAgger rollout (corrector in loop, noise prior)",
                 seed=seed, model=Path(model_path).name, mode=mode,
                 n_windows=len(X0), n_frames=len(rows),
                 joint_rms_rad=rms, joint_max_rad=float(np.abs(jerr).max()),
                 pos_range_mm=[float(a[:, 14:17].min()), float(a[:, 14:17].max())],
                 thrust_range_N=[float(a[:, 17:21].sum(1).min()),
                                 float(a[:, 17:21].sum(1).max())])
    np.savez(out / "windows.npz",
             X0=np.asarray(X0, dtype=np.float64),
             Tgt=np.asarray(Tgt, dtype=np.float64),
             Ud=np.asarray(Ud, dtype=np.float64),
             applied=np.asarray(App, dtype=np.float64),
             meta=np.asarray(meta, dtype=np.int64))
    (out / "rollout_stats.json").write_text(json.dumps(stats, indent=2),
                                            encoding="utf-8")
    log("2.4 collect seed=%d windows=%d rms=%.5f max=%.5f" %
        (seed, len(X0), rms, stats["joint_max_rad"]))
    return q_cmd
