# -*- coding: utf-8 -*-
"""build_graph_ff_edges_0deg.py -- 0° 构型的图耦合前馈冻结（与 90° 的 graph_ff_edges.npz 同结构）。

来源：Physicist 的 0° 重辨识块 `results/r5_coupling_0deg/ident0.npz`（只读）。
- `graph_ff.py` 运行时只用 `G1`、`sd_joint`、`sd_com` 自己算 com 块（L45–48），
  所以本文件必须与 90° 版同 schema：`G1 / joints / torque / w_phys / sd_joint / sd_tau / sd_com / channels`；
- 另加 `G0 / com_idx / w_com`（加法字段，不破坏同结构消费方），并做一致性自检：
  `w_phys` 与 `ident0.W0_tau`、`w_com` 与 `ident0.W0_com` 应一致（残差写进 meta）。

输出：`results/w5_table1_ff_0deg/graph_ff_edges_0deg.npz` + `graph_ff_edges_0deg.meta.json`
（新目录、拒绝覆盖；90° 的 `results/w5_table1_ff/` 只读）
运行时用法：`--w7-ff-edges results/w5_table1_ff_0deg/graph_ff_edges_0deg.npz`
"""
import hashlib
import json
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent
SRC = ROOT / "results" / "r5_coupling_0deg" / "ident0.npz"
OUT = ROOT / "results" / "w5_table1_ff_0deg"
CH = ["joint_pan", "joint_lift", "joint_elbow", "joint_wrist_flex", "joint_wrist_roll",
      "joint_gripper", "pos_x", "pos_y", "pos_z", "vel_x", "vel_y", "vel_z",
      "roll", "pitch", "yaw", "rate_x", "rate_y", "rate_z",
      "com_x", "com_y", "com_z", "torque_x", "torque_y", "torque_z",
      "rotor_0", "rotor_1", "rotor_2", "rotor_3"]
JOINTS = list(range(6))
TORQUE = list(range(21, 24))
COM = [18, 19, 20]


def sha256(p: Path) -> str:
    return hashlib.sha256(p.read_bytes()).hexdigest()


def main() -> int:
    if not SRC.exists():
        raise SystemExit("missing ident0: " + str(SRC))
    z = np.load(SRC)
    G1 = np.asarray(z["G1"], dtype=np.float64)
    G0 = np.asarray(z["G0"], dtype=np.float64)
    sd_joint = np.asarray(z["sd_joint"], dtype=np.float64)
    sd_tau = np.asarray(z["sd_tau"], dtype=np.float64)
    sd_com = np.asarray(z["sd_com"], dtype=np.float64)
    W0_tau = np.asarray(z["W0_tau"], dtype=np.float64)
    W0_com = np.asarray(z["W0_com"], dtype=np.float64)

    w_phys = G1[np.ix_(JOINTS, TORQUE)] * (sd_tau[None, :] / sd_joint[:, None])
    w_com = G1[np.ix_(JOINTS, COM)] * (sd_com[None, :] / sd_joint[:, None])

    d_tau = float(np.max(np.abs(w_phys - W0_tau)))
    d_com = float(np.max(np.abs(w_com - W0_com)))

    OUT.mkdir(parents=True, exist_ok=True)
    target = OUT / "graph_ff_edges_0deg.npz"
    if target.exists():
        raise SystemExit("refuse overwrite: " + str(target))
    np.savez(target, G1=G1, G0=G0,
             joints=np.array(JOINTS), torque=np.array(TORQUE),
             com_idx=np.array(COM),
             w_phys=w_phys, w_com=w_com,
             sd_joint=sd_joint, sd_tau=sd_tau, sd_com=sd_com,
             channels=np.array(CH))

    edges_tau = {f"{CH[j]}->{CH[t]}": float(w_phys[i, k])
                 for i, j in enumerate(JOINTS) for k, t in enumerate(TORQUE)
                 if abs(w_phys[i, k]) > 1e-12}
    edges_com = {f"{CH[j]}->{CH[c]}": float(w_com[i, k])
                 for i, j in enumerate(JOINTS) for k, c in enumerate(COM)
                 if abs(w_com[i, k]) > 1e-12}
    meta = dict(
        task="0° 构图耦合前馈：冻结图与单位换算（与 90° graph_ff_edges.npz 同 schema）",
        protocol="results/r5_coupling_0deg/protocol.md（Physicist 预注册）+ results/w7_2p4b_60hz_0deg/protocol.md",
        source_block=str(SRC.relative_to(ROOT)).replace("\\", "/"),
        source_sha256=sha256(SRC),
        config_rotation_deg=10.336857,
        config_rotation_axis=[-0.706416, -0.706416, -0.044183],
        rotation_note=("0° 资产相对 legacy 90° 资产的 MountJoint 相对旋转；夹爪轴方向只变 7.311°，"
                       "耦合通道随臂总成旋转故用 R_quat（见 results/r5_yaw0/mount_rotation_check.json）"),
        joints=JOINTS, torque_axes=TORQUE, com_axes=COM,
        w_phys_formula="G1[joints, torque] * sd_tau/sd_joint",
        w_com_formula="G1[joints, com] * sd_com/sd_joint",
        consistency_vs_ident0=dict(max_abs_w_phys_minus_W0_tau=d_tau,
                                   max_abs_w_com_minus_W0_com=d_com),
        edges_w_phys=edges_tau, edges_w_com=edges_com,
        runtime_note=("graph_ff.py 只用 G1/sd_joint/sd_com 自算 com 块（L45–48）；"
                      "用法 --w7-ff-edges results/w5_table1_ff_0deg/graph_ff_edges_0deg.npz"),
        edges_sha256=sha256(target),
    )
    (OUT / "graph_ff_edges_0deg.meta.json").write_text(
        json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(dict(edges_w_phys=edges_tau, edges_w_com=edges_com,
                          max_abs_w_phys_minus_W0_tau=d_tau,
                          max_abs_w_com_minus_W0_com=d_com,
                          sha256=meta["edges_sha256"]), ensure_ascii=False, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
