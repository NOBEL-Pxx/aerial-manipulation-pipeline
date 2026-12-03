# -*- coding: utf-8 -*-
"""check_collision_ab.py -- A: instance proxy 里的 CollisionAPI；B: PhysX 射线探测

A（USD 侧）：用 Usd.TraverseInstanceProxies 遍历，数 Mesh / CollisionAPI，
             特别是 moving_jaw 下有没有碰撞体（默认 Traverse 不进入 instance proxy）。
B（物理侧）：在仿真里对"手指位置"和"机身"各打一条 PhysX 射线，
             看是否命中机器人 —— 这是"那里到底有没有碰撞体"的直接证据。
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
FLAT = os.path.join(BASE, "assets", "mounted_arl_so101_ry180.usd")
LOG = os.path.join(BASE, "collision_ab.log")
FINGER_LEN = 0.082


def log(m):
    line = "[%s] %s" % (time.strftime("%H:%M:%S"), m)
    print(line, flush=True)
    with open(LOG, "a", encoding="utf-8") as f:
        f.write(line + "\n")


def part_a():
    from pxr import Usd, UsdGeom, UsdPhysics
    log("=== A: USD 侧（含 instance proxy）===")
    st = Usd.Stage.Open(FLAT)
    pred = Usd.TraverseInstanceProxies()
    n_all = n_mesh = n_col = 0
    jaw_mesh = jaw_col = 0
    col_paths = []
    for p in st.Traverse(pred):
        n_all += 1
        s = str(p.GetPath())
        if p.IsA(UsdGeom.Mesh):
            n_mesh += 1
            if "moving_jaw" in s:
                jaw_mesh += 1
        if p.HasAPI(UsdPhysics.CollisionAPI):
            n_col += 1
            col_paths.append(s)
            if "moving_jaw" in s:
                jaw_col += 1
    log("  prim 总数（含代理）= %d" % n_all)
    log("  Mesh 数 = %d   moving_jaw 下 Mesh = %d" % (n_mesh, jaw_mesh))
    log("  CollisionAPI 数 = %d   moving_jaw 下 = %d" % (n_col, jaw_col))
    for s in col_paths[:12]:
        log("     col: %s" % s.split("MountedArm/SO101/")[-1])
    return n_col, jaw_col


def part_b():
    log("")
    log("=== B: PhysX 射线探测 ===")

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
        spawn=sim_utils.UsdFileCfg(usd_path=FLAT),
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
    e0 = torch.tensor([0])
    zv = torch.zeros((1, 6))
    hold = torch.tensor([[0.0, 0.0, 1.50, 0.0, 0.0, 0.0, 1.0]], dtype=torch.float32)
    for _ in range(300):
        r.actuators.target_command.set_position_mask(
            value=torch.tensor([[0, 0, 0, 0, 0, 1.4]], dtype=torch.float32))
        r.write_root_pose_to_sim_index(root_pose=hold, env_ids=e0)
        r.write_root_velocity_to_sim_index(root_velocity=zv, env_ids=e0)
        r.write_data_to_sim()
        sim.step(render=False)
        scene.update(DT)

    root = r.data.root_pos_w.torch[0].cpu().numpy().astype(np.float64)
    jaw = r.data.body_pos_w.torch[0, ijaw].cpu().numpy().astype(np.float64)
    q = r.data.body_quat_w.torch[0, ijaw].cpu().numpy().astype(np.float64)
    w_, x_, y_, z_ = q
    R = np.array([
        [1 - 2 * (y_ * y_ + z_ * z_), 2 * (x_ * y_ - w_ * z_), 2 * (x_ * z_ + w_ * y_)],
        [2 * (x_ * y_ + w_ * z_), 1 - 2 * (x_ * x_ + z_ * z_), 2 * (y_ * z_ - w_ * x_)],
        [2 * (x_ * z_ - w_ * y_), 2 * (y_ * z_ + w_ * x_), 1 - 2 * (x_ * x_ + y_ * y_)]])
    fdir = R @ np.array([0.0, -1.0, 0.0])
    mid = jaw + fdir * (FINGER_LEN * 0.5)
    log("  jaw=(%.3f,%.3f,%.3f)  指方向=(%+.3f,%+.3f,%+.3f)  手指中点=(%.3f,%.3f,%.3f)"
        % (*jaw, *fdir, *mid))

    import omni.physx
    sqi = omni.physx.get_physx_scene_query_interface()

    def ray(name, origin, direction, dist=0.6):
        o = tuple(float(v) for v in origin)
        d = np.array(direction, dtype=np.float64)
        d = d / np.linalg.norm(d)
        dt_ = tuple(float(v) for v in d)
        try:
            hit = sqi.raycast(o, dt_, dist, False)
        except Exception as e:
            log("  %s: raycast 失败 %s" % (name, e))
            return None
        if isinstance(hit, dict) and hit.get("hit"):
            pos = hit.get("position")
            log("  %-22s 命中 ✅  distance=%.4f  collider=%s  pos=%s"
                % (name, hit.get("distance", -1),
                   str(hit.get("collision", "?"))[-60:],
                   tuple(round(float(v), 3) for v in pos) if pos else "?"))
            return True
        log("  %-22s 未命中 ❌（穿过 %.2f m 无障碍）" % (name, dist))
        return False

    # 1) 横穿手指中点
    side = np.cross(fdir, np.array([0.0, 0.0, 1.0]))
    if np.linalg.norm(side) < 1e-6:
        side = np.array([1.0, 0.0, 0.0])
    side = side / np.linalg.norm(side)
    ray("手指中点(横穿)", mid + side * 0.30, -side, 0.6)
    # 2) 沿手指方向
    ray("沿手指方向", jaw - fdir * 0.05, fdir, 0.5)
    # 3) 对照：机身（应该有碰撞体）
    ray("机身对照(横穿)", root + np.array([0.5, 0.0, 0.0]), np.array([-1.0, 0.0, 0.0]), 1.0)
    # 4) 对照：地面（必须有）
    ray("地面对照", np.array([3.0, 3.0, 1.0]), np.array([0.0, 0.0, -1.0]), 2.0)
    log("DONE")


try:
    n_col, jaw_col = part_a()
    part_b()
finally:
    app.close()
