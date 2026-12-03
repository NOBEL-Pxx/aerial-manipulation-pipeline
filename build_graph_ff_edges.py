# -*- coding: utf-8 -*-
"""build_graph_ff_edges.py -- 表 1 图耦合前馈的冻结图与单位换算（只读 E1 legacy 语料）

protocol: results/w5_table1_ff/protocol.md
- 用与 1.2 相同的估计器在 1106/1107 configs 0-39 上辨识 G1；
- 取 joints(0-5) -> torque(21-23) 的跨组边，存物理增益 w_phys[j,a]=G1[j,torque_a]*sd_tau_a/sd_joint_j；
- 同时存关节/力矩/CoM 的标准差，供运行时换算。
"""
import hashlib
import json
import sys
from pathlib import Path

import numpy as np
import torch

ROOT = Path(__file__).resolve().parent
E2 = ROOT / "results" / "causal_yaw90_e2"
OUT = ROOT / "results" / "w5_table1_ff"
CORE = Path(r"C:\Users\Administrator\Downloads\CausalPhi_CVPR\core")
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(CORE))

from module2_control import estimate_corpus_base_matrices_control  # noqa: E402

CH = ["joint_pan", "joint_lift", "joint_elbow", "joint_wrist_flex", "joint_wrist_roll",
      "joint_gripper", "pos_x", "pos_y", "pos_z", "vel_x", "vel_y", "vel_z",
      "roll", "pitch", "yaw", "rate_x", "rate_y", "rate_z",
      "com_x", "com_y", "com_z", "torque_x", "torque_y", "torque_z",
      "rotor_0", "rotor_1", "rotor_2", "rotor_3"]
JOINTS = list(range(6))
TORQUE = list(range(21, 24))


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    if (OUT / "graph_ff_edges.npz").exists():
        raise RuntimeError("Refusing overwrite: " + str(OUT / "graph_ff_edges.npz"))
    wins, deltas = [], []
    for s in (1106, 1107):
        z = np.load(E2 / ("seed_%d" % s) / "long_steps.npz")
        post = torch.from_numpy(z["post"].astype(np.float64))
        fact = torch.from_numpy(z["factual"].astype(np.float64))
        meta = z["metadata"]
        sel = np.isin(meta[:, 0], list(range(40)))
        d = (post - fact)[sel]
        mu = d.mean(dim=(0, 1), keepdim=True)
        sd = d.std(dim=(0, 1), keepdim=True).clamp(min=1e-9)
        wins.append(((d - mu) / sd).unsqueeze(-1))
        deltas.append(d)
    w = torch.cat(wins, 0)
    full = torch.cat(deltas, 0).numpy().reshape(-1, 28)
    _, _, G0, G1 = estimate_corpus_base_matrices_control(
        w, channel_names=CH, lmbda_law=0.05, integrator_prior=True)
    G1 = G1.numpy()
    sd = full.std(0).clip(1e-9)
    sd_joint = sd[JOINTS]
    sd_tau = sd[TORQUE]
    sd_com = sd[[18, 19, 20]]
    w_phys = G1[np.ix_(JOINTS, TORQUE)] * (sd_tau[None, :] / sd_joint[:, None])
    np.savez(OUT / "graph_ff_edges.npz",
             G1=G1, joints=np.array(JOINTS), torque=np.array(TORQUE),
             w_phys=w_phys, sd_joint=sd_joint, sd_tau=sd_tau, sd_com=sd_com,
             channels=np.array(CH))
    meta = dict(
        task="表 1 图耦合前馈：冻结图与单位换算",
        protocol="results/w5_table1_ff/protocol.md",
        estimator="module2_control.estimate_corpus_base_matrices_control "
                  "(lmbda_law=0.05, integrator_prior=True)",
        corpus="results/causal_yaw90_e2 seeds 1106/1107 configs 0-39 (read-only)",
        joints=JOINTS, torque_axes=TORQUE,
        edges_w_phys=dict((f"{CH[j]}->{CH[t]}", float(w_phys[i, k]))
                          for i, j in enumerate(JOINTS) for k, t in enumerate(TORQUE)
                          if abs(w_phys[i, k]) > 1e-12),
        sd_note="sd from the same training delta (physical units); files_sha256="
                + json.dumps({str(p.name): hashlib.sha256(p.read_bytes()).hexdigest()
                              for p in [E2 / "seed_1106" / "long_steps.npz",
                                        E2 / "seed_1107" / "long_steps.npz"]}),
        edges_sha256=hashlib.sha256((OUT / "graph_ff_edges.npz").read_bytes()).hexdigest(),
    )
    (OUT / "graph_ff_edges.meta.json").write_text(
        json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(dict(edges=meta["edges_w_phys"],
                          sd_joint=sd_joint.tolist(),
                          sd_tau=sd_tau.tolist()), ensure_ascii=False, indent=1))
    print("### DONE")


if __name__ == "__main__":
    main()
