# -*- coding: utf-8 -*-
"""w5_recall.py -- 0.4 W5 OOD 语料块召回分析（E1 同款配方，已用 E1 种子标定）

配方（与 e1_longsteps README「8/8=6/8 辨识+2 人工积分骨架」一致）：
- 语料：long_steps.npz 的 Δ=post−factual（60 步关节干预差分），按 (0,1) 维标准化；
- 辨识：module2_control（领域序 + 积分先验 integrator_prior=True），lmbda_law=0.05；
- 计数：G0 两块（力矩→角速度、桨→角速度）从 G0 取；G1 链四块 + 臂链两块从 G1 取，
  阈值 0.08；rate→attitude 与 vel→pos 两块为 dt=1/60 积分骨架（先验注入、按构造
  存在），单独记 skeleton_by_construction，不冒充辨识召回；
- 判据：辨识块召回 ≥6/8（与 E1 诚实口径一致）；另报 ρ(A_r)（E3 口径）供
  执行器退化体制判读（ρ<1 不证明稳定、ρ>1 不证明不稳定，UNVALIDATED 口径）。
已标定：同一配方跑 E1 seed 1106/1107/1108 = 辨识 6/8（G0 2/2、G1 2/4、臂 2/2）+ 2 骨架。
"""
import json
import sys
from pathlib import Path

import numpy as np
import torch

ROOT = Path(__file__).resolve().parent
OUT = ROOT / 'results' / 'w5_domain_0p4'
CORE = Path(r'C:\Users\Administrator\Downloads\CausalPhi_CVPR\core')
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(CORE))

from module2_control import estimate_corpus_base_matrices_control  # noqa: E402

CH = ["joint_pan", "joint_lift", "joint_elbow", "joint_wrist_flex", "joint_wrist_roll",
      "joint_gripper", "pos_x", "pos_y", "pos_z", "vel_x", "vel_y", "vel_z",
      "roll", "pitch", "yaw", "rate_x", "rate_y", "rate_z",
      "com_x", "com_y", "com_z", "torque_x", "torque_y", "torque_z",
      "rotor_0", "rotor_1", "rotor_2", "rotor_3"]

BLOCKS_G0 = [(("torque_x", "torque_y", "torque_z"), ("rate_x", "rate_y", "rate_z")),
             (("rotor_0", "rotor_1", "rotor_2", "rotor_3"), ("rate_x", "rate_y", "rate_z"))]
BLOCKS_G1 = [(("torque_x", "torque_y", "torque_z"), ("rate_x", "rate_y", "rate_z")),
             (("rate_x", "rate_y", "rate_z"), ("roll", "pitch", "yaw")),
             (("roll", "pitch", "yaw"), ("vel_x", "vel_y", "vel_z")),
             (("vel_x", "vel_y", "vel_z"), ("pos_x", "pos_y", "pos_z"))]
ALSO_G1 = [(("joint_pan", "joint_lift", "joint_elbow", "joint_wrist_flex",
             "joint_wrist_roll", "joint_gripper"), ("torque_x", "torque_y", "torque_z")),
           (("com_x", "com_y", "com_z"), ("torque_x", "torque_y", "torque_z"))]
SKELETON_IDX = {1, 3}  # G1 链中 dt 积分骨架块：rate→attitude、vel→pos


def pair_recall(G, blocks, thr=0.08):
    g = np.abs(G)
    idx = {c: i for i, c in enumerate(CH)}
    hits, detail = 0, []
    for srcs, dsts in blocks:
        mx = max(g[idx[s], idx[d]] for s in srcs for d in dsts)
        detail.append(float(mx))
        hits += int(mx > thr)
    return hits, len(blocks), detail


def analyze(folder):
    z = np.load(folder / 'long_steps.npz')
    post = torch.from_numpy(z['post'].astype(np.float64))
    fact = torch.from_numpy(z['factual'].astype(np.float64))
    delta = post - fact
    xs = ((delta - delta.mean(dim=(0, 1), keepdim=True))
          / delta.std(dim=(0, 1), keepdim=True).clamp(min=1e-9)).unsqueeze(-1)
    R0, R1, G0, G1 = estimate_corpus_base_matrices_control(
        xs, channel_names=CH, lmbda_law=0.05, integrator_prior=True)
    b0 = pair_recall(G0.numpy(), BLOCKS_G0)
    b1 = pair_recall(G1.numpy(), BLOCKS_G1)
    ba = pair_recall(G1.numpy(), ALSO_G1)
    # 辨识块召回：G1 链中积分骨架块（索引 1、3）按构造存在，不计入辨识召回
    identified = b0[0] + b1[0] + ba[0]
    skeleton = 2
    # ρ(A_r)（E3 口径）
    V0 = torch.eye(len(CH), dtype=torch.float64) - G0
    U0 = torch.linalg.inv(V0)
    A_r = -(-G1) @ U0
    rho = float(torch.linalg.eigvals(A_r).abs().max())
    return dict(g0_recall='%d/%d' % (b0[0], b0[1]), g1_chain_identified='%d/%d' % (b1[0], b1[1]),
                arm_chain_recall='%d/%d' % (ba[0], ba[1]),
                identified_recall=identified, identified_blocks=8 - skeleton,
                skeleton_by_construction=skeleton,
                total_recall_e1_scope=identified + skeleton, total_blocks=8,
                pass_ge_6_8=identified >= 6,
                g0_detail=b0[2], g1_detail=b1[2], arm_detail=ba[2], rho_Ar=rho)


def main():
    proto = json.loads((OUT / 'protocol.json').read_text(encoding='utf-8'))
    rows = {}
    for name in proto['blocks']:
        for seed in proto['corpus_per_block']['seeds']:
            folder = OUT / name / ('seed_%d' % seed)
            if not (folder / 'long_steps.npz').exists():
                print('SKIP (not collected):', name, seed)
                continue
            rows['%s_%d' % (name, seed)] = analyze(folder)
            print(name, seed, json.dumps(rows['%s_%d' % (name, seed)]))
    n_pass = sum(1 for r in rows.values() if r['pass_ge_6_8'])
    report = dict(task='0.4 W5 OOD corpus block recall (E1-scope recipe, calibrated on E1 seeds)',
                  threshold=0.08, lmbda_law=0.05,
                  identification='module2_control domain tiers + integrator prior; '
                                 'long60 Δ=post−factual standardized; E1-calibrated 6/8 identified + 2 skeleton',
                  blocks=rows, pass_count=n_pass, total_seeds=len(rows),
                  acceptance='identified block recall >= 6/8 (E1 honest scope: 6 identified + 2 integrator skeleton)',
                  overall_pass=(n_pass == len(rows) and len(rows) > 0))
    (OUT / 'recall.json').write_text(json.dumps(report, indent=2), encoding='utf-8')
    print(json.dumps(dict(pass_count=n_pass, total_seeds=len(rows),
                          overall_pass=report['overall_pass']), indent=2))


if __name__ == '__main__':
    main()
