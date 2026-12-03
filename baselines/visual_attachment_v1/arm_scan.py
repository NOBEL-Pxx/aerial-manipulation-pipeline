import os
os.environ["OMNI_KIT_ACCEPT_EULA"] = "YES"

from isaacsim import SimulationApp
app = SimulationApp({"headless": True})

import itertools
import math
import numpy as np
import torch
from pxr import UsdPhysics

from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets import ArticulationCfg
from isaaclab.scene import InteractiveScene, InteractiveSceneCfg
import isaaclab.sim as sim_utils
from isaaclab.sim import SimulationCfg, SimulationContext
from isaaclab.sim.utils.stage import use_stage
from isaaclab.utils import configclass

ASSET = r"C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat\assets\mounted_arl_so101_down.usd"

robot_cfg = ArticulationCfg(
    prim_path="{ENV_REGEX_NS}/Robot",
    spawn=sim_utils.UsdFileCfg(usd_path=ASSET),
    init_state=ArticulationCfg.InitialStateCfg(pos=(0.0, 0.0, 1.0)),
    actuators={
        "arm": ImplicitActuatorCfg(
            joint_names_expr=["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"],
            stiffness=400.0, damping=80.0, effort_limit=10.0, velocity_limit=10.0),
        "gripper": ImplicitActuatorCfg(
            joint_names_expr=["gripper"], stiffness=17.8, damping=0.6,
            effort_limit=10.0, velocity_limit=10.0),
    },
)

@configclass
class SceneCfg(InteractiveSceneCfg):
    robot = robot_cfg

sim = SimulationContext(SimulationCfg(device="cpu", use_newton_actuators=False, dt=1.0 / 60.0))
with use_stage(sim.stage):
    scene = InteractiveScene(SceneCfg(num_envs=1, env_spacing=2.0))
    sim.reset()
    scene.reset()

robot = scene["robot"]
gi = robot.body_names.index("gripper")
root_pose = torch.tensor([[0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]], dtype=torch.float32)
root_vel = torch.zeros((1, 6), dtype=torch.float32)

print("joint_names", robot.joint_names)
print("body_names", robot.body_names)
print("num_base_dofs", robot.num_base_dofs)
print("limits", robot.data.soft_joint_pos_limits.torch[0].cpu().numpy())
for prim in sim.stage.Traverse():
    path = str(prim.GetPath())
    if "gripper" in path.lower() or "jaw" in path.lower():
        print("gripper_prim", path,
              "rigid", prim.HasAPI(UsdPhysics.RigidBodyAPI),
              "collision", prim.HasAPI(UsdPhysics.CollisionAPI))
app.close()
raise SystemExit(0)

poses = {
    "home": [0, 0, 0, 0, 0, 1.4],
    "lift_m40": [0, math.radians(-40), 0, 0, 0, 1.4],
    "lift_p40": [0, math.radians(40), 0, 0, 0, 1.4],
    "elbow_m50": [0, 0, math.radians(-50), 0, 0, 1.4],
    "elbow_p50": [0, 0, math.radians(50), 0, 0, 1.4],
    "wrist_m50": [0, 0, 0, math.radians(-50), 0, 1.4],
    "wrist_p50": [0, 0, 0, math.radians(50), 0, 1.4],
    "bend_a": [0, math.radians(-35), math.radians(55), math.radians(-20), 0, 1.4],
    "bend_b": [0, math.radians(35), math.radians(-55), math.radians(20), 0, 1.4],
    "pan_p30": [math.radians(30), 0, 0, 0, 0, 1.4],
    "pan_m30": [math.radians(-30), 0, 0, 0, 0, 1.4],
    "comp_e_m30": [0, 0, math.radians(-30), math.radians(30), 0, 1.4],
    "comp_e_m40": [0, 0, math.radians(-40), math.radians(40), 0, 1.4],
    "comp_e_m50": [0, 0, math.radians(-50), math.radians(50), 0, 1.4],
    "comp_e_m60": [0, 0, math.radians(-60), math.radians(60), 0, 1.4],
    "comp_l_m20_e_m40": [0, math.radians(-20), math.radians(-40), math.radians(60), 0, 1.4],
    "comp_l_m30_e_m50": [0, math.radians(-30), math.radians(-50), math.radians(80), 0, 1.4],
    "comp_l_p20_e_m60": [0, math.radians(20), math.radians(-60), math.radians(40), 0, 1.4],
    "comp_l_p30_e_m70": [0, math.radians(30), math.radians(-70), math.radians(40), 0, 1.4],
}

for name, values in poses.items():
    q = torch.tensor([values], dtype=torch.float32)
    robot.write_root_pose_to_sim_index(root_pose=root_pose)
    robot.write_root_velocity_to_sim_index(root_velocity=root_vel)
    robot.write_joint_position_to_sim_index(position=q)
    robot.write_joint_velocity_to_sim_index(velocity=torch.zeros_like(q))
    scene.write_data_to_sim()
    sim.step(render=False)
    scene.update(1.0 / 60.0)
    p = robot.data.body_pos_w.torch[0, gi].cpu().numpy() - root_pose[0, :3].numpy()
    quat = robot.data.body_quat_w.torch[0, gi].cpu().numpy()
    masses = robot.data.body_mass.torch[0]
    coms = robot.data.body_com_pos_w.torch[0]
    com = ((coms * masses[:, None]).sum(0) / masses.sum()).cpu().numpy() - root_pose[0, :3].numpy()
    print(name, "gripper", np.round(p, 4), "quat", np.round(quat, 4), "com", np.round(com, 4))

targets = {
    "side": np.array([0.2434, -0.3653]),
    "entry": np.array([0.3084, -0.3653]),
    "lift": np.array([0.3084, -0.2053]),
}
best = {name: [] for name in targets}
for lift_deg in range(-40, 46, 5):
    for elbow_deg in range(-90, 6, 5):
        wrist_deg = -(lift_deg + elbow_deg)
        if not -90 <= wrist_deg <= 90:
            continue
        values = [0, math.radians(lift_deg), math.radians(elbow_deg),
                  math.radians(wrist_deg), 0, 1.4]
        q = torch.tensor([values], dtype=torch.float32)
        robot.write_root_pose_to_sim_index(root_pose=root_pose)
        robot.write_root_velocity_to_sim_index(root_velocity=root_vel)
        robot.write_joint_position_to_sim_index(position=q)
        robot.write_joint_velocity_to_sim_index(velocity=torch.zeros_like(q))
        scene.write_data_to_sim()
        sim.step(render=False)
        scene.update(1.0 / 60.0)
        p = robot.data.body_pos_w.torch[0, gi].cpu().numpy() - root_pose[0, :3].numpy()
        center_yz = p[1:3] + np.array([0.0165, -0.032])
        for name, target in targets.items():
            score = float(np.linalg.norm(center_yz - target))
            best[name].append((score, lift_deg, elbow_deg, wrist_deg, center_yz.copy()))

for name, rows in best.items():
    print("best", name)
    for score, lift_deg, elbow_deg, wrist_deg, center_yz in sorted(rows)[:8]:
        print(" ", round(score, 4), [lift_deg, elbow_deg, wrist_deg], np.round(center_yz, 4))

free_targets = {
    "free_side": np.array([0.1800, -0.3800]),
    "free_entry": np.array([0.2650, -0.3800]),
    "free_lift": np.array([0.2650, -0.2200]),
    "free_waypoint": np.array([0.2000, -0.2740]),
}
free_best = {name: [] for name in free_targets}
for lift_deg in range(-40, 41, 10):
    for elbow_deg in range(-90, 1, 10):
        for wrist_deg in range(-20, 91, 10):
            values = [0, math.radians(lift_deg), math.radians(elbow_deg),
                      math.radians(wrist_deg), 0, 1.4]
            q = torch.tensor([values], dtype=torch.float32)
            robot.write_root_pose_to_sim_index(root_pose=root_pose)
            robot.write_root_velocity_to_sim_index(root_velocity=root_vel)
            robot.write_joint_position_to_sim_index(position=q)
            robot.write_joint_velocity_to_sim_index(velocity=torch.zeros_like(q))
            scene.write_data_to_sim()
            sim.step(render=False)
            scene.update(1.0 / 60.0)
            p = robot.data.body_pos_w.torch[0, gi].cpu().numpy() - root_pose[0, :3].numpy()
            quat = robot.data.body_quat_w.torch[0, gi].cpu().numpy()
            center_yz = p[1:3] + np.array([0.0165, -0.032])
            attitude_deg = abs(lift_deg + elbow_deg + wrist_deg)
            for name, target in free_targets.items():
                position_error = float(np.linalg.norm(center_yz - target))
                score = position_error + 0.0004 * attitude_deg
                free_best[name].append(
                    (score, position_error, attitude_deg, lift_deg, elbow_deg, wrist_deg,
                     center_yz.copy(), quat.copy()))

for name, rows in free_best.items():
    print("best", name)
    for row in sorted(rows)[:10]:
        score, position_error, attitude_deg, lift_deg, elbow_deg, wrist_deg, center_yz, quat = row
        print(" ", round(score, 4), round(position_error, 4), round(attitude_deg, 1),
              [lift_deg, elbow_deg, wrist_deg], np.round(center_yz, 4), np.round(quat, 3))

app.close()
