# -*- coding: utf-8 -*-
"""w7_2p2b_collect.py -- 2.2b 闭环实测态语料采集（健康 baseline，修正器不在环）

协议：results/w7_2p2b_corpus/protocol.json（跑前冻结）。
- 工况：90° 资产 + baseline010 + CoM 前馈 + hover v3 + legacy tool tracking（E2 同 flags）。
- 每 trial：240 帧沉降 → 360 帧 5 关节正弦参考（同 2.2 参考族）→ 每帧记一窗：
  X0=28 通道步前状态、Tgt=[8,6] 目标进度、Ud=[8,6] 专家 du 开环窗（clip ±0.02）。
- 健康 policy：du_expert = clip((j_settle+ref[t+1]) − j_now, ±0.02)，逐帧施加。
- 输出（拒绝覆盖）：windows.npz + schema.json（含资产/脚本 SHA）。
"""
import hashlib
import json
import os
import sys
from pathlib import Path

import numpy as np

_HOME = Path(__file__).resolve().parent
sys.path.insert(0, str(_HOME))

SETTLE = 240
TRIAL = 360
CHUNK = 8
FREQS = [0.2, 0.35, 0.5, 0.65, 0.8]
DU_MAX = 0.02
CH = ["joint_pan", "joint_lift", "joint_elbow", "joint_wrist_flex", "joint_wrist_roll",
      "joint_gripper", "pos_x", "pos_y", "pos_z", "vel_x", "vel_y", "vel_z",
      "roll", "pitch", "yaw", "rate_x", "rate_y", "rate_z",
      "com_x", "com_y", "com_z", "torque_x", "torque_y", "torque_z",
      "rotor_0", "rotor_1", "rotor_2", "rotor_3"]


def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""):
            h.update(b)
    return h.hexdigest()


def run(c):
    import __main__ as main
    DT, ARGS = main.DT, main.ARGS
    log = main.log
    seed = ARGS.w7_2p2b_seed
    out = Path(ARGS.w7_2p2b_output
               or str(_HOME / "results/w7_2p2b_corpus/tmp"))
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

    # ---- 参考轨迹（同 2.2 族）----
    rng = np.random.default_rng(seed)
    phases = rng.uniform(0, 2 * np.pi, 5)
    ref = np.zeros((TRIAL + CHUNK, 6))
    for t in range(TRIAL + CHUNK):
        ref[t, :5] = 0.02 * np.sin(2 * np.pi * np.asarray(FREQS) * (t * DT) + phases)

    # ---- 沉降 ----
    q_cmd = home.copy()
    for i in range(SETTLE):
        set_target(q_cmd)
        step(sample(q_cmd))
    j_settle = robot.data.joint_pos.torch[0, ids[:6]].cpu().numpy().copy()
    log("2.2b collect seed=%d settle done j_settle=%s" %
        (seed, np.round(j_settle, 4).tolist()))

    X0, Tgt, Ud, meta = [], [], [], []
    try:
        for t in range(TRIAL):
            j_now = robot.data.joint_pos.torch[0, ids[:6]].cpu().numpy()
            s28 = state28()                                    # 步前状态（施加前）
            tgt = (j_settle + ref[t + 1:t + 1 + CHUNK]) - j_now
            tgt[:, 5] = 0.0
            ud = np.zeros((CHUNK, 6))
            for k in range(CHUNK):
                ud[k, :5] = np.clip((j_settle + ref[t + k + 1])[:5] - j_now[:5],
                                    -DU_MAX, DU_MAX)
            ud[:, 5] = 0.0
            X0.append(s28)
            Tgt.append(tgt)
            Ud.append(ud)
            meta.append([t, seed])
            q_cmd[:6] = q_cmd[:6] + ud[0]                      # 健康 policy，逐帧
            set_target(q_cmd)
            step(sample(q_cmd))
    except RuntimeError as exc:
        log("2.2b 中止: %s" % exc)

    os.makedirs(str(out), exist_ok=True)
    np.savez(out / "windows.npz", X0=np.asarray(X0), Tgt=np.asarray(Tgt),
             Ud=np.asarray(Ud), meta=np.asarray(meta))
    asset = os.path.join(str(_HOME), "assets", "mounted_arl_so101_down_yaw_m90_candidate.usda")
    schema = dict(task="2.2b closed-loop corpus (healthy baseline, no corrector in loop)",
                  seed=seed, n_windows=len(X0), dt=DT,
                  regime="yaw90 + baseline010 + CoM ff + hover v3 + legacy tool tracking",
                  trajectory="5 joints, amp 0.02 rad, freqs [0.2,0.35,0.5,0.65,0.8] Hz, phases from seed",
                  policy="du_expert[k]=clip((j_settle+ref[t+k+1])-j_now, ±0.02), applied frame-by-frame",
                  channels=CH, x0_desc="joints(6)/pos(3)/lin_vel(3)/euler(3)/body_rate(3)/body_com(3)/torque(3)/motor(4)",
                  gripper_not_commanded=True,
                  split="train 5201-5208, val 5209-5210, held 5211-5212",
                  asset_sha256=sha256(asset),
                  source_sha256=dict(collector=sha256(str(_HOME / "w7_2p2b_collect.py")),
                                     teleop=sha256(str(_HOME / "teleop_m1.py"))),
                  stats_note="raw physical values; compute stats on train split, floor state xsd at 1e-2")
    (out / "schema.json").write_text(json.dumps(schema, indent=2), encoding="utf-8")
    log("2.2b seed=%d windows=%d saved" % (seed, len(X0)))
    return q_cmd
