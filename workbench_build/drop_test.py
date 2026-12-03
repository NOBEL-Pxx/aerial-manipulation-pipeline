# -*- coding: utf-8 -*-
"""drop_test.py -- 落体测试：方块自由落到手指上，看是否停在手指上

不瞬移、不强行写机体，纯重力：
  A 方块从"指尖正上方 25 cm"落下
  B 对照：方块从"机身上方正上方 30 cm"落下（机身有 24 个碰撞体，应停住）

判据：
  A 停在高处（≈ 指尖高度）-> 手指碰撞有效
  A 落到地面（z≈0.025）  -> 手指碰撞被过滤
"""
import os
import sys
import time

os.environ["OMNI_KIT_ACCEPT_EULA"] = "YES"
from isaacsim import SimulationApp

app = SimulationApp({"headless": True})

import numpy as np
import torch

BASE = r"C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat"
ASSET = os.path.join(BASE, "assets", "mounted_arl_so101_ry180.usd")
LOG = os.path.join(BASE, "drop_test.log")

CUBE = 0.05
FINGER_LEN = 0.082
ROOT_Z = 1.50


def log(m):
    line = "[%s] %s" % (time.strftime("%H:%M:%S"), m)
    print(line, flush=True)
    with open(LOG, "a", encoding="utf-8") as f:
        f.write(line + "\n")


def main():
    open(LOG, "w", encoding="utf-8").close()
    log("=== 落体测试 ===")

    import warp as wp
    wp.init()
    from isaaclab.actuators import ImplicitActuatorCfg
    from isaaclab.assets import ArticulationCfg, RigidObjectCfg, AssetBaseCfg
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
        init_state=ArticulationCfg.InitialStateCfg(pos=(0.0, 0.0, ROOT_Z)),
        actuators={"arm": ImplicitActuatorCfg(
            joint_names_expr=["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"],
            stiffness=400.0, damping=80.0, effort_limit=10.0, velocity_limit=10.0),
            "gripper": ImplicitActuatorCfg(joint_names_expr=["gripper"], stiffness=17.8, damping=0.6,
                                           effort_limit=10.0, velocity_limit=10.0)})

    def mk_cube(name, mass, color):
        return RigidObjectCfg(
            prim_path="{ENV_REGEX_NS}/%s" % name,
            spawn=sim_utils.CuboidCfg(
                size=(CUBE, CUBE, CUBE),
                rigid_props=sim_utils.UsdPhysicsRigidBodyCfg(),
                mass_props=sim_utils.MassCfg(mass=mass),
                collision_props=sim_utils.UsdPhysicsCollisionCfg(),
                visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=color)),
            init_state=RigidObjectCfg.InitialStateCfg(pos=(0.0, 0.0, 5.0)))

    @configclass
    class S(InteractiveSceneCfg):
        robot = robot_cfg
        cubeA = mk_cube("CubeA", 0.05, (0.92, 0.15, 0.10))
        cubeB = mk_cube("CubeB", 0.05, (0.10, 0.55, 0.92))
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
        cA = scene["cubeA"]
        cB = scene["cubeB"]

    bn = list(r.body_names)
    ijaw = bn.index("moving_jaw_so101_v1")
    e0 = torch.tensor([0])
    zv = torch.zeros((1, 6))
    hold = torch.tensor([[0.0, 0.0, ROOT_Z, 0.0, 0.0, 0.0, 1.0]], dtype=torch.float32)

    def step(grip, n):
        for _ in range(n):
            r.actuators.target_command.set_position_mask(
                value=torch.tensor([[0, 0, 0, 0, 0, grip]], dtype=torch.float32))
            r.write_root_pose_to_sim_index(root_pose=hold, env_ids=e0)
            r.write_root_velocity_to_sim_index(root_velocity=zv, env_ids=e0)
            r.write_data_to_sim()
            sim.step(render=False)
            scene.update(DT)

    # 先稳定（张开）
    step(1.4, 300)
    root = r.data.root_pos_w.torch[0].cpu().numpy().astype(np.float64)
    jaw = r.data.body_pos_w.torch[0, ijaw].cpu().numpy().astype(np.float64)
    q = r.data.body_quat_w.torch[0, ijaw].cpu().numpy().astype(np.float64)
    w_, x_, y_, z_ = q
    R = np.array([
        [1 - 2 * (y_ * y_ + z_ * z_), 2 * (x_ * y_ - w_ * z_), 2 * (x_ * z_ + w_ * y_)],
        [2 * (x_ * y_ + w_ * z_), 1 - 2 * (x_ * x_ + z_ * z_), 2 * (y_ * z_ - w_ * x_)],
        [2 * (x_ * z_ - w_ * y_), 2 * (y_ * z_ + w_ * x_), 1 - 2 * (x_ * x_ + y_ * y_)]])
    fdir = R @ np.array([0.0, -1.0, 0.0])
    tip = jaw + fdir * FINGER_LEN
    log("root=(%.3f,%.3f,%.3f)  jaw=(%.3f,%.3f,%.3f)" % (*root, *jaw))
    log("指方向=(%+.3f,%+.3f,%+.3f)  指尖=(%.3f,%.3f,%.3f)" % (*fdir, *tip))

    # A: 落到指尖上方 25 cm；B: 落到机身上方 30 cm
    posA = torch.tensor([[float(tip[0]), float(tip[1]), float(tip[2]) + 0.25 + CUBE / 2,
                          0.0, 0.0, 0.0, 1.0]], dtype=torch.float32)
    posB = torch.tensor([[float(root[0]) + 0.22, float(root[1]), float(root[2]) + 0.30,
                          0.0, 0.0, 0.0, 1.0]], dtype=torch.float32)
    for c, p in ((cA, posA), (cB, posB)):
        c.write_root_pose_to_sim_index(root_pose=p, env_ids=e0)
        c.write_root_velocity_to_sim_index(root_velocity=torch.zeros((1, 6)), env_ids=e0)
        c.write_data_to_sim()
    log("A 初始 z=%.3f（目标：指尖 %.3f 上方 25cm）" % (float(posA[0, 2]), tip[2]))
    log("B 初始 z=%.3f（目标：机身上方 30cm）" % float(posB[0, 2]))

    for k in range(6):
        step(1.4, 60)
        za = float(cA.data.root_pos_w.torch[0, 2])
        zb = float(cB.data.root_pos_w.torch[0, 2])
        va = float(cA.data.root_lin_vel_w.torch[0, 2])
        vb = float(cB.data.root_lin_vel_w.torch[0, 2])
        log("  t=%4.2fs  A z=%.3f vz=%+.2f   B z=%.3f vz=%+.2f" % ((k + 1) * 1.0, za, va, zb, vb))

    za = float(cA.data.root_pos_w.torch[0, 2])
    zb = float(cB.data.root_pos_w.torch[0, 2])
    log("")
    log("=== 结果 ===")
    log("A 最终 z = %.3f  （起始 %.3f，指尖 %.3f，地面 0.025）" % (za, float(posA[0, 2]), tip[2]))
    log("B 最终 z = %.3f  （起始 %.3f，机身 %.3f）" % (zb, float(posB[0, 2]), root[2]))
    if za > tip[2] - 0.06:
        log("A: 停在手指附近 ✅ 手指碰撞有效")
    elif za < 0.06:
        log("A: 落到地面 ❌ 方块穿过手指 —— 手指碰撞被过滤")
    else:
        log("A: 停在中间高度 z=%.3f，需看图判断" % za)
    if zb > root[2] - 0.10:
        log("B: 停在机身附近 ✅ 机身碰撞有效")
    else:
        log("B: 落到 z=%.3f ❌ 机身碰撞也无效" % zb)
    log("DONE")


try:
    main()
finally:
    app.close()
