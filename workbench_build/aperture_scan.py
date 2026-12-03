# -*- coding: utf-8 -*-
"""probe_aperture_geom.py -- 用实测几何算钳口开度随指令角的变化

两指的几何来自 STL 实测包围盒（视觉与碰撞尺寸一致，已验证）：
  动指 moving_jaw:        x[-0.0123,+0.0100] y[-0.0820,+0.0100] z[-0.0051,+0.0429]
  固定指 wrist_roll_follower: 网格相对刚体绕 x 翻 180°，
                        原 x[-0.0352,+0.0300] y[-0.0242,+0.0278] z[-0.0001,+0.1054]
                        -> 刚体系 x[-0.0352,+0.0300] y[-0.0278,+0.0242] z[-0.1054,-0.0001]

对每个 grip 指令：读两刚体的世界位姿 -> 把各自 8 个角点变到世界 ->
沿"两刚体连线的投影"求两者之间的间隙 = 钳口开度。
"""
import os
import sys
import math
import time

os.environ["OMNI_KIT_ACCEPT_EULA"] = "YES"
from isaacsim import SimulationApp

app = SimulationApp({"headless": True})

import numpy as np
import torch

BASE = r"C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat"
ASSET = os.path.join(BASE, "assets", "mounted_arl_so101_ry180.usd")
LOG = os.path.join(BASE, "aperture_geom.log")

BOX_JAW = ((-0.0123, 0.0100), (-0.0820, 0.0100), (-0.0051, 0.0429))
BOX_FIX = ((-0.0352, 0.0300), (-0.0278, 0.0242), (-0.1054, -0.0001))
GRIPS = [1.4, 1.2, 1.0, 0.8, 0.6, 0.4, 0.2, 0.0]


def log(m):
    line = "[%s] %s" % (time.strftime("%H:%M:%S"), m)
    print(line, flush=True)
    with open(LOG, "a", encoding="utf-8") as f:
        f.write(line + "\n")


def corners(box):
    (x0, x1), (y0, y1), (z0, z1) = box
    out = []
    for x in (x0, x1):
        for y in (y0, y1):
            for z in (z0, z1):
                out.append([x, y, z, 1.0])
    return np.array(out)


def pose_matrix(p, q):
    w_, x_, y_, z_ = q
    R = np.array([
        [1 - 2 * (y_ * y_ + z_ * z_), 2 * (x_ * y_ - w_ * z_), 2 * (x_ * z_ + w_ * y_)],
        [2 * (x_ * y_ + w_ * z_), 1 - 2 * (x_ * x_ + z_ * z_), 2 * (y_ * z_ - w_ * x_)],
        [2 * (x_ * z_ - w_ * y_), 2 * (y_ * z_ + w_ * x_), 1 - 2 * (x_ * x_ + y_ * y_)]])
    M = np.eye(4)
    M[:3, :3] = R
    M[:3, 3] = p
    return M


def main():
    open(LOG, "w", encoding="utf-8").close()
    log("=== 钳口开度（几何计算）===")

    import warp as wp
    wp.init()
    from isaaclab.actuators import ImplicitActuatorCfg
    from isaaclab.assets import ArticulationCfg, AssetBaseCfg
    import isaaclab.sim as sim_utils
    from isaaclab.scene import InteractiveScene, InteractiveSceneCfg
    from isaaclab.sim import SimulationCfg, SimulationContext
    from isaaclab.sim.utils.stage import use_stage
    from isaaclab.utils import configclass
    import isaaclab_physx.assets.articulation.articulation as _art
    _art.Articulation._log_articulation_info = lambda self: None

    robot_cfg = ArticulationCfg(
        prim_path="{ENV_REGEX_NS}/Robot",
        spawn=sim_utils.UsdFileCfg(usd_path=ASSET),
        init_state=ArticulationCfg.InitialStateCfg(pos=(0.0, 0.0, 1.50)),
        actuators={"arm": ImplicitActuatorCfg(
            joint_names_expr=["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"],
            stiffness=400.0, damping=80.0, effort_limit=10.0, velocity_limit=10.0),
            "gripper": ImplicitActuatorCfg(joint_names_expr=["gripper"], stiffness=17.8, damping=0.6,
                                           effort_limit=10.0, velocity_limit=10.0)})

    @configclass
    class S(InteractiveSceneCfg):
        robot = robot_cfg
        dome = AssetBaseCfg(prim_path="/World/Dome", spawn=sim_utils.DomeLightCfg(intensity=1200.0))
        ground_plane = AssetBaseCfg(prim_path="/World/ground", collision_group=-1,
                                    spawn=sim_utils.GroundPlaneCfg())

    sim = SimulationContext(SimulationCfg(device="cpu", use_newton_actuators=False, dt=1.0 / 60.0))
    with use_stage(sim.stage):
        scene = InteractiveScene(S(num_envs=1, env_spacing=6.0))
        sim.reset()
        scene.reset()
        DT = 1.0 / 60.0
        r = scene["robot"]

    bn = list(r.body_names)
    ijaw = bn.index("moving_jaw_so101_v1")
    igrip = bn.index("gripper")
    e0 = torch.tensor([0])
    zv = torch.zeros((1, 6))
    hold = torch.tensor([[0.0, 0.0, 1.50, 0.0, 0.0, 0.0, 1.0]], dtype=torch.float32)

    CJ = corners(BOX_JAW)
    CF = corners(BOX_FIX)

    def step(grip, n):
        for _ in range(n):
            r.actuators.target_command.set_position_mask(
                value=torch.tensor([[0, 0, 0, 0, 0, grip]], dtype=torch.float32))
            r.write_root_pose_to_sim_index(root_pose=hold, env_ids=e0)
            r.write_root_velocity_to_sim_index(root_velocity=zv, env_ids=e0)
            r.write_data_to_sim()
            sim.step(render=False)
            scene.update(DT)

    step(1.4, 400)
    log("%-6s %-9s %-9s %-10s %-10s %-9s" %
        ("grip", "中心距", "投影间隙", "jaw中心", "fix中心", "指角(rad)"))
    log("-" * 72)
    rows = []
    for gv in GRIPS:
        step(gv, 120)
        pj = r.data.body_pos_w.torch[0, ijaw].cpu().numpy().astype(np.float64)
        pf = r.data.body_pos_w.torch[0, igrip].cpu().numpy().astype(np.float64)
        qj = r.data.body_quat_w.torch[0, ijaw].cpu().numpy().astype(np.float64)
        qf = r.data.body_quat_w.torch[0, igrip].cpu().numpy().astype(np.float64)
        Mj = pose_matrix(pj, qj)
        Mf = pose_matrix(pf, qf)
        Wj = (Mj @ CJ.T).T[:, :3]
        Wf = (Mf @ CF.T).T[:, :3]
        axis = pf - pj
        n = np.linalg.norm(axis)
        axis = axis / n if n > 1e-9 else np.array([1.0, 0.0, 0.0])
        # 沿轴线投影：动指占 [a_min,a_max]，固定指占 [b_min,b_max]
        pa = Wj @ axis
        pb = Wf @ axis
        # 取投影区间的"内侧"边界：动指靠固定指的一侧 = 靠近 b 的那端
        if pa.mean() > pb.mean():
            a_in = pa.min()
            b_in = pb.max()
        else:
            a_in = pa.max()
            b_in = pb.min()
        gap = abs(a_in - b_in)
        ang = float(r.data.joint_pos.torch[0, list(r.joint_names).index("gripper")].item())
        rows.append((gv, n, gap, ang))
        log("%-6.2f %-9.4f %-9.4f (%+.3f,%+.3f,%+.3f) (%+.3f,%+.3f,%+.3f) %-9.3f"
            % (gv, n, gap, pj[0], pj[1], pj[2], pf[0], pf[1], pf[2], ang))

    log("")
    gaps = [r[2] for r in rows]
    log("开合范围: grip=%.1f -> 间隙 %.4f m ; grip=%.1f -> 间隙 %.4f m"
        % (rows[0][0], rows[0][2], rows[-1][0], rows[-1][2]))
    log("最大开口 = %.4f m (%.1f cm)" % (max(gaps), max(gaps) * 100))
    log("判定：能夹的最大方块边长约 %.1f cm（需小于最大开口并留余量）" % (max(gaps) * 100))
    log("DONE")


try:
    main()
finally:
    app.close()
