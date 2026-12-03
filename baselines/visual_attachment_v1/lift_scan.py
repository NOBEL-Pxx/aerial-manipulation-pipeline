import os
os.environ["OMNI_KIT_ACCEPT_EULA"] = "YES"

from isaacsim import SimulationApp
app = SimulationApp({"headless": True})

import math
import numpy as np
import torch

from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets import ArticulationCfg
from isaaclab.scene import InteractiveScene, InteractiveSceneCfg
import isaaclab.sim as sim_utils
from isaaclab.sim import SimulationCfg, SimulationContext
from isaaclab.sim.utils.stage import use_stage
from isaaclab.utils import configclass

ASSET = r"C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat\assets\mounted_arl_so101_down.usd"
GRIP_CENTER_HOME_WORLD = torch.tensor([0.009, 0.0165, -0.032], dtype=torch.float32)
TARGET_YZ = np.array([0.2856, -0.1568])


def rotation_matrix(quaternion):
    x, y, z, w = quaternion.unbind(-1)
    return torch.stack([
        1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w),
        2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w),
        2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y),
    ], dim=-1).reshape(-1, 3, 3)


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
gripper_index = robot.body_names.index("gripper")
root_pose = torch.tensor([[0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]], dtype=torch.float32)
root_vel = torch.zeros((1, 6), dtype=torch.float32)


def set_pose(lift_deg, elbow_deg, wrist_deg):
    values = [0.0, math.radians(lift_deg), math.radians(elbow_deg),
              math.radians(wrist_deg), 0.0, 0.15]
    q = torch.tensor([values], dtype=torch.float32)
    robot.write_root_pose_to_sim_index(root_pose=root_pose)
    robot.write_root_velocity_to_sim_index(root_velocity=root_vel)
    robot.write_joint_position_to_sim_index(position=q)
    robot.write_joint_velocity_to_sim_index(velocity=torch.zeros_like(q))
    scene.write_data_to_sim()
    sim.step(render=False)
    scene.update(1.0 / 60.0)


set_pose(0, 0, 0)
home_quat = robot.data.body_quat_w.torch[0, gripper_index].view(1, 4)
center_local = (rotation_matrix(home_quat).transpose(1, 2)
                @ GRIP_CENTER_HOME_WORLD.view(1, 3, 1)).squeeze()

best = []
for lift_deg in range(-20, 61, 5):
    for elbow_deg in range(-40, 81, 5):
        for wrist_deg in range(-90, 91, 5):
            set_pose(lift_deg, elbow_deg, wrist_deg)
            position = robot.data.body_pos_w.torch[0, gripper_index] - root_pose[0, :3]
            quaternion = robot.data.body_quat_w.torch[0, gripper_index].view(1, 4)
            offset = (rotation_matrix(quaternion) @ center_local.view(1, 3, 1)).squeeze()
            center = (position + offset).cpu().numpy()
            position_error = float(np.linalg.norm(center[1:3] - TARGET_YZ))
            attitude_error = abs(lift_deg + elbow_deg + wrist_deg)
            score = position_error + 0.00015 * attitude_error
            best.append((score, position_error, attitude_error,
                         lift_deg, elbow_deg, wrist_deg, center.copy()))

print("target_yz", TARGET_YZ)
for row in sorted(best)[:30]:
    score, position_error, attitude_error, lift_deg, elbow_deg, wrist_deg, center = row
    print(round(score, 5), round(position_error, 5), attitude_error,
          [lift_deg, elbow_deg, wrist_deg], np.round(center, 5))

app.close()
