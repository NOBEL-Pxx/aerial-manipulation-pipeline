# -*- coding: utf-8 -*-
"""grasp_frac2.py -- 修正版：每轮硬复位方块 + 二次对准（消除漂移）

修正了上一版的三个缺陷：
  1) 方块复位后清速度并等待稳定（上一版被前一轮推歪 4-7 cm）
  2) 就位后再测一次、把残差补掉（二次对准）
  3) 每轮都回到悬停位重新开始

f 扫 0.15 / 0.25 / 0.35 / 0.45 / 0.55（目标点 = 固定指尖 + f*(动指尖-固定指尖)）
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
LOG = os.path.join(BASE, "grasp_frac2.log")

TABLE_H = 0.85
CUBE = 0.05
CUBE_Z = TABLE_H + CUBE / 2 + 0.001
GRIP_OPEN, GRIP_CLOSE = 1.4, 0.0
JAW_TIP = np.array([0.0, -0.082, 0.0])
FIX_TIP = np.array([0.0, 0.0, -0.105])
FRACS = [0.15, 0.25, 0.35, 0.45, 0.55]


def log(m):
    line = "[%s] %s" % (time.strftime("%H:%M:%S"), m)
    print(line, flush=True)
    with open(LOG, "a", encoding="utf-8") as f:
        f.write(line + "\n")


def quat_R(q):
    w_, x_, y_, z_ = q
    return np.array([
        [1 - 2 * (y_ * y_ + z_ * z_), 2 * (x_ * y_ - w_ * z_), 2 * (x_ * z_ + w_ * y_)],
        [2 * (x_ * y_ + w_ * z_), 1 - 2 * (x_ * x_ + z_ * z_), 2 * (y_ * z_ - w_ * x_)],
        [2 * (x_ * z_ - w_ * y_), 2 * (y_ * z_ + w_ * x_), 1 - 2 * (x_ * x_ + y_ * y_)]])


def main():
    open(LOG, "w", encoding="utf-8").close()
    log("=== 修正版分档抓取 f=%s ===" % FRACS)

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
        init_state=ArticulationCfg.InitialStateCfg(pos=(0.0, 0.0, 1.40)),
        actuators={"arm": ImplicitActuatorCfg(
            joint_names_expr=["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"],
            stiffness=400.0, damping=80.0, effort_limit=10.0, velocity_limit=10.0),
            "gripper": ImplicitActuatorCfg(joint_names_expr=["gripper"], stiffness=17.8, damping=0.6,
                                           effort_limit=10.0, velocity_limit=10.0)})
    cube_cfg = RigidObjectCfg(
        prim_path="{ENV_REGEX_NS}/Cube",
        spawn=sim_utils.CuboidCfg(
            size=(CUBE, CUBE, CUBE),
            rigid_props=sim_utils.UsdPhysicsRigidBodyCfg(),
            mass_props=sim_utils.MassCfg(mass=0.05),
            collision_props=sim_utils.UsdPhysicsCollisionCfg(),
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.92, 0.12, 0.12))),
        init_state=RigidObjectCfg.InitialStateCfg(pos=(0.0, 0.0, CUBE_Z)))
    table_cfg = AssetBaseCfg(
        prim_path="/World/Table",
        spawn=sim_utils.CuboidCfg(
            size=(1.2, 1.2, TABLE_H),
            rigid_props=sim_utils.UsdPhysicsRigidBodyCfg(kinematic_enabled=True),
            collision_props=sim_utils.UsdPhysicsCollisionCfg(),
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.62, 0.60, 0.56))),
        init_state=AssetBaseCfg.InitialStateCfg(pos=(0.0, 0.0, TABLE_H / 2)))

    @configclass
    class S(InteractiveSceneCfg):
        robot = robot_cfg
        cube = cube_cfg
        table = table_cfg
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
        cube = scene["cube"]

    bn = list(r.body_names)
    ijaw = bn.index("moving_jaw_so101_v1")
    igrip = bn.index("gripper")
    ig = list(r.joint_names).index("gripper")
    e0 = torch.tensor([0])
    zv = torch.zeros((1, 6))
    HOVER = 1.40
    hold = torch.tensor([[0.0, 0.0, HOVER, 0.0, 0.0, 0.0, 1.0]], dtype=torch.float32)

    def step(grip, n, root=None):
        rt = hold if root is None else root
        for _ in range(n):
            r.actuators.target_command.set_position_mask(
                value=torch.tensor([[0, 0, 0, 0, 0, grip]], dtype=torch.float32))
            r.write_root_pose_to_sim_index(root_pose=rt, env_ids=e0)
            r.write_root_velocity_to_sim_index(root_velocity=zv, env_ids=e0)
            r.write_data_to_sim()
            sim.step(render=False)
            scene.update(DT)

    def tips():
        pj = r.data.body_pos_w.torch[0, ijaw].cpu().numpy().astype(np.float64)
        qj = r.data.body_quat_w.torch[0, ijaw].cpu().numpy().astype(np.float64)
        pf = r.data.body_pos_w.torch[0, igrip].cpu().numpy().astype(np.float64)
        qf = r.data.body_quat_w.torch[0, igrip].cpu().numpy().astype(np.float64)
        return pj + quat_R(qj) @ JAW_TIP, pf + quat_R(qf) @ FIX_TIP

    def reset_cube():
        cube.write_root_pose_to_sim_index(
            root_pose=torch.tensor([[0.0, 0.0, CUBE_Z, 0.0, 0.0, 0.0, 1.0]]), env_ids=e0)
        cube.write_root_velocity_to_sim_index(root_velocity=torch.zeros((1, 6)), env_ids=e0)
        cube.write_data_to_sim()
        for _ in range(20):
            r.write_root_pose_to_sim_index(root_pose=hold, env_ids=e0)
            r.write_root_velocity_to_sim_index(root_velocity=zv, env_ids=e0)
            r.write_data_to_sim()
            sim.step(render=False)
            scene.update(DT)
        return cube.data.root_pos_w.torch[0].cpu().numpy().astype(np.float64)

    step(GRIP_OPEN, 400)
    tj, tf = tips()
    root0 = r.data.root_pos_w.torch[0].cpu().numpy().astype(np.float64)
    log("动指尖 rel_root=(%+.4f,%+.4f,%+.4f)" % tuple(tj - root0))
    log("固定指尖 rel_root=(%+.4f,%+.4f,%+.4f)" % tuple(tf - root0))
    log("两指尖间距 = %.4f m" % float(np.linalg.norm(tj - tf)))

    best = None
    for f in FRACS:
        step(GRIP_OPEN, 40, hold)
        c0 = reset_cube()
        tj, tf = tips()
        tgt = tf + f * (tj - tf)
        root_now = r.data.root_pos_w.torch[0].cpu().numpy().astype(np.float64)
        off = tgt - root_now
        base = np.array([-off[0], -off[1], CUBE_Z - off[2]])

        # 就位
        root_t = torch.tensor([[float(base[0]), float(base[1]), float(base[2]),
                                0.0, 0.0, 0.0, 1.0]], dtype=torch.float32)
        step(GRIP_OPEN, 130, root_t)

        # 二次对准：再测一次，把残差补掉
        for k in range(3):
            tj2, tf2 = tips()
            tgt2 = tf2 + f * (tj2 - tf2)
            cnow = cube.data.root_pos_w.torch[0].cpu().numpy().astype(np.float64)
            res = cnow - tgt2
            if np.linalg.norm(res) < 0.006:
                break
            base = base + res
            root_t = torch.tensor([[float(base[0]), float(base[1]), float(base[2]),
                                    0.0, 0.0, 0.0, 1.0]], dtype=torch.float32)
            step(GRIP_OPEN, 60, root_t)

        tj3, tf3 = tips()
        tgt3 = tf3 + f * (tj3 - tf3)
        cnow = cube.data.root_pos_w.torch[0].cpu().numpy().astype(np.float64)
        d_align = float(np.linalg.norm(tgt3 - cnow))
        log("f=%.2f 目标=(%.4f,%.4f,%.4f) 方块=(%.4f,%.4f,%.4f) 偏差=%.4f"
            % (f, *tgt3, *cnow, d_align))

        vals = []
        for i in range(150):
            r.actuators.target_command.set_position_mask(
                value=torch.tensor([[0, 0, 0, 0, 0, GRIP_CLOSE]], dtype=torch.float32))
            r.write_root_pose_to_sim_index(root_pose=root_t, env_ids=e0)
            r.write_root_velocity_to_sim_index(root_velocity=zv, env_ids=e0)
            r.write_data_to_sim()
            sim.step(render=False)
            scene.update(DT)
            if i >= 135:
                vals.append(abs(float(r.data.applied_torque.torch[0, ig].item())))
        z0 = float(cube.data.root_pos_w.torch[0, 2])
        root_up = torch.tensor([[float(base[0]), float(base[1]), float(base[2] + 0.08),
                                 0.0, 0.0, 0.0, 1.0]], dtype=torch.float32)
        step(GRIP_CLOSE, 200, root_up)
        z1 = float(cube.data.root_pos_w.torch[0, 2])
        dzz = z1 - z0
        ok = dzz > 0.03
        log("     力矩=%.5f  方块 z %.4f -> %.4f  Δz=%+.4f  %s"
            % (float(np.mean(vals)), z0, z1, dzz, "GRASPED ✅" if ok else "no"))
        if ok and best is None:
            best = (f, dzz, d_align, float(np.mean(vals)))

    log("")
    log("=== 结论 ===")
    if best:
        log("抓取成功: f=%.2f  抬升 %.4f m  对准偏差 %.4f  力矩 %.5f" % best)
    else:
        log("五档全部未夹起")
    log("DONE")


try:
    main()
finally:
    app.close()
