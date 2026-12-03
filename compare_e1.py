# -*- coding: utf-8 -*-
"""compare_e1.py -- 上游 std vs 控制域变体 的同一指标对比"""
import os
import numpy as np

E2 = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\causal_yaw90_e2"
CH = ["joint_pan", "joint_lift", "joint_elbow", "joint_wrist_flex", "joint_wrist_roll",
      "joint_gripper", "pos_x", "pos_y", "pos_z", "vel_x", "vel_y", "vel_z",
      "roll", "pitch", "yaw", "rate_x", "rate_y", "rate_z",
      "com_x", "com_y", "com_z", "torque_x", "torque_y", "torque_z",
      "rotor_0", "rotor_1", "rotor_2", "rotor_3"]

BLOCKS_G1 = [(("torque_x", "torque_y", "torque_z"), ("rate_x", "rate_y", "rate_z")),
             (("rate_x", "rate_y", "rate_z"), ("roll", "pitch", "yaw")),
             (("roll", "pitch", "yaw"), ("vel_x", "vel_y", "vel_z")),
             (("vel_x", "vel_y", "vel_z"), ("pos_x", "pos_y", "pos_z"))]
BLOCKS_G0 = [(("torque_x", "torque_y", "torque_z"), ("rate_x", "rate_y", "rate_z")),
             (("rotor_0", "rotor_1", "rotor_2", "rotor_3"), ("rate_x", "rate_y", "rate_z"))]
ALSO_G1 = [(("joint_pan", "joint_lift", "joint_elbow", "joint_wrist_flex",
             "joint_wrist_roll", "joint_gripper"), ("torque_x", "torque_y", "torque_z")),
           (("com_x", "com_y", "com_z"), ("torque_x", "torque_y", "torque_z"))]


def pair_recall(G, blocks, thr=0.08):
    g = np.abs(G)
    idx = {c: i for i, c in enumerate(CH)}
    hits = 0
    for srcs, dsts in blocks:
        ok = any(g[idx[s], idx[d]] > thr for s in srcs for d in dsts)
        hits += int(ok)
    return hits, len(blocks)


def main():
    up = np.load(os.path.join(E2, "e1_upstream", "upstream_std_result.npz"))
    ct = np.load(os.path.join(E2, "e1_control", "control_result.npz"))
    rows = [("上游 std", up["g0"], up["g1"]), ("控制域变体", ct["g0"], ct["g1"])]
    print("%-12s %6s %6s %14s %14s %16s %16s" %
          ("方法", "G0边", "G1边", "同帧块召回", "跨步链块召回", "跨步+臂链块召回", "总块召回"))
    for name, g0, g1 in rows:
        nz0 = int((np.abs(g0) > 0.08).sum())
        nz1 = int((np.abs(g1) > 0.08).sum())
        b0 = pair_recall(g0, BLOCKS_G0)
        b1 = pair_recall(g1, BLOCKS_G1)
        ba = pair_recall(g1, ALSO_G1)
        tot = (b0[0] + b1[0] + ba[0], b0[1] + b1[1] + ba[1])
        print("%-12s %6d %6d %11d/%d %12d/%d %14d/%d %13d/%d"
              % (name, nz0, nz1, b0[0], b0[1], b1[0], b1[1], ba[0], ba[1], tot[0], tot[1]))
    print("### 块对定义：G0 = 力矩→角速度、桨→角速度；G1 链 = 力矩→角速度→姿态→速度→位置；")
    print("### 附加 G1 = 关节→力矩、CoM→力矩（臂的动力学链）")


if __name__ == "__main__":
    main()
