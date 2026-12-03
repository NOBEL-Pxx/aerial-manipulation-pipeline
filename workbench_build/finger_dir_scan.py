# -*- coding: utf-8 -*-
"""probe_finger_dir.py -- 测某个资产下"手指伸出方向"（世界坐标）

判据：指伸出方向的 z 分量 < -0.07 才算"朝下"（能抓地面/桌面上的物体）。

用法: python probe_finger_dir.py <asset.usd> <tag>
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
LOG = os.path.join(BASE, "finger_dir.log")
FINGER_LEN = 0.082     # STL 实测：手指沿连杆局部 -y 伸出 82 mm（取近端）


def log(m):
    line = "[%s] %s" % (time.strftime("%H:%M:%S"), m)
    print(line, flush=True)
    with open(LOG, "a", encoding="utf-8") as f:
        f.write(line + "\n")


def main():
    asset = sys.argv[1]
    tag = sys.argv[2] if len(sys.argv) > 2 else "?"
    log("=== %s : %s ===" % (tag, os.path.basename(asset)))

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
        spawn=sim_utils.UsdFileCfg(usd_path=asset),
        init_state=ArticulationCfg.InitialStateCfg(pos=(0.0, 0.0, 2.0)),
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
    hold = torch.tensor([[0.0, 0.0, 2.0, 0.0, 0.0, 0.0, 1.0]], dtype=torch.float32)

    for _ in range(500):
        r.actuators.target_command.set_position_mask(
            value=torch.tensor([[0, 0, 0, 0, 0, 1.4]], dtype=torch.float32))
        r.write_root_pose_to_sim_index(root_pose=hold, env_ids=e0)
        r.write_root_velocity_to_sim_index(root_velocity=zv, env_ids=e0)
        r.write_data_to_sim()
        sim.step(render=False)
        scene.update(DT)

    root = r.data.root_pos_w.torch[0].cpu().numpy().astype(np.float64)
    jaw = r.data.body_pos_w.torch[0, ijaw].cpu().numpy().astype(np.float64)
    grip = r.data.body_pos_w.torch[0, igrip].cpu().numpy().astype(np.float64)
    q = r.data.body_quat_w.torch[0, ijaw].cpu().numpy().astype(np.float64)

    w_, x_, y_, z_ = q
    R = np.array([
        [1 - 2 * (y_ * y_ + z_ * z_), 2 * (x_ * y_ - w_ * z_), 2 * (x_ * z_ + w_ * y_)],
        [2 * (x_ * y_ + w_ * z_), 1 - 2 * (x_ * x_ + z_ * z_), 2 * (y_ * z_ - w_ * x_)],
        [2 * (x_ * z_ - w_ * y_), 2 * (y_ * z_ + w_ * x_), 1 - 2 * (x_ * x_ + y_ * y_)]])

    d = R @ np.array([0.0, -1.0, 0.0])       # 手指沿局部 -y
    tip = jaw + d * FINGER_LEN

    log("jaw 四元数 (w,x,y,z) = (%.4f,%.4f,%.4f,%.4f)" % tuple(q))
    log("jaw 原点 rel_root = (%+.4f,%+.4f,%+.4f)" % tuple(jaw - root))
    log("gripper  rel_root = (%+.4f,%+.4f,%+.4f)" % tuple(grip - root))
    log("指方向(世界) = (%+.4f,%+.4f,%+.4f)" % tuple(d))
    log("指尖   rel_root = (%+.4f,%+.4f,%+.4f)" % tuple(tip - root))
    verdict = "朝下 ✅ 可以抓" if d[2] < -0.7 else ("朝上 ❌ 抓不到" if d[2] > 0.7 else "接近水平 ⚠️")
    log("判定: 指方向 z=%+.3f -> %s" % (d[2], verdict))
    log("TAG=%s  DIRZ=%+.4f" % (tag, d[2]))
    log("DONE")


try:
    main()
finally:
    app.close()
