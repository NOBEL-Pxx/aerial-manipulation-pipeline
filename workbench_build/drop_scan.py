# -*- coding: utf-8 -*-
"""drop_grid.py -- 落体网格：定位机械臂"真实碰撞体积"在哪

做法：一个方块反复使用，从 jaw 周围 7x7 网格（±35 cm）上方落下，
记录停住的 z。停在高处 = 撞到碰撞体；落到地面 = 那里没有碰撞体。

输出：一张 7x7 的"停住高度"表 —— 就是臂碰撞体积的真实占位。
     如果命中区偏离视觉手指 ~30 cm，说明碰撞代理放错了位置。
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
LOG = os.path.join(BASE, "drop_grid.log")

CUBE = 0.04
ROOT_Z = 1.50
GRID = [-0.35, -0.23, -0.12, 0.0, 0.12, 0.23, 0.35]


def log(m):
    line = "[%s] %s" % (time.strftime("%H:%M:%S"), m)
    print(line, flush=True)
    with open(LOG, "a", encoding="utf-8") as f:
        f.write(line + "\n")


def main():
    open(LOG, "w", encoding="utf-8").close()
    log("=== 落体网格：臂碰撞体积定位 ===")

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
    probe_cfg = RigidObjectCfg(
        prim_path="{ENV_REGEX_NS}/Probe",
        spawn=sim_utils.CuboidCfg(
            size=(CUBE, CUBE, CUBE),
            rigid_props=sim_utils.UsdPhysicsRigidBodyCfg(),
            mass_props=sim_utils.MassCfg(mass=0.02),
            collision_props=sim_utils.UsdPhysicsCollisionCfg(),
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.95, 0.35, 0.05))),
        init_state=RigidObjectCfg.InitialStateCfg(pos=(0.0, 0.0, 3.0)))

    @configclass
    class S(InteractiveSceneCfg):
        robot = robot_cfg
        probe = probe_cfg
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
        probe = scene["probe"]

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

    step(1.4, 300)
    jaw = r.data.body_pos_w.torch[0, ijaw].cpu().numpy().astype(np.float64)
    log("jaw = (%.4f,%.4f,%.4f)   探针方块 %.0f cm" % (*jaw, CUBE * 100))
    log("网格：相对 jaw 的 (dx, dy)，各 ±35 cm；从 jaw_z+0.40 落下")

    rest = {}
    for dy in GRID:
        row = "dy=%+.2f " % dy
        for dx in GRID:
            px = jaw[0] + dx
            py = jaw[1] + dy
            pz = jaw[2] + 0.40
            pose = torch.tensor([[float(px), float(py), float(pz), 0.0, 0.0, 0.0, 1.0]],
                                dtype=torch.float32)
            probe.write_root_pose_to_sim_index(root_pose=pose, env_ids=e0)
            probe.write_root_velocity_to_sim_index(root_velocity=torch.zeros((1, 6)), env_ids=e0)
            probe.write_data_to_sim()
            step(1.4, 110)
            z = float(probe.data.root_pos_w.torch[0, 2])
            rest[(dx, dy)] = z
            # 相对 jaw 的高度：> jaw-0.10 视为撞到臂
            rel = z - jaw[2]
            row += " %6.2f " % rel
        log(row)

    log("")
    log("表中数字 = 停住高度相对 jaw 原点的差值（m）")
    log("  > -0.10  -> 停在臂上（碰撞体在这里）")
    log("  < -0.90  -> 落到地面（jaw 高度 %.2f，地面 0）" % jaw[2])
    hits = [(dx, dy, rest[(dx, dy)] - jaw[2]) for (dx, dy) in rest
            if rest[(dx, dy)] - jaw[2] > -0.10]
    log("")
    log("=== 命中点 %d / %d ===" % (len(hits), len(rest)))
    for dx, dy, rel in sorted(hits, key=lambda t: -t[2])[:14]:
        log("  dx=%+.2f dy=%+.2f  停住高度差=%+.3f" % (dx, dy, rel))
    if hits:
        hx = np.mean([h[0] for h in hits])
        hy = np.mean([h[1] for h in hits])
        log("命中区中心（相对 jaw）= (%+.3f, %+.3f) m" % (hx, hy))
        log("=> 对比视觉手指（应在 jaw 附近、沿指方向 8 cm 内）")
    else:
        log("没有任何落点撞到臂 -> 碰撞体积不在 ±35 cm 范围，或探针直接穿过")
    log("DONE")


try:
    main()
finally:
    app.close()
