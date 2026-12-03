import asyncio
import math
import os
import time
import traceback

import numpy as np
import omni.kit.app
import omni.timeline
import omni.usd
import torch
from pxr import Gf, Usd, UsdGeom, UsdPhysics

PROJECT_DIR = r"C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat"
ASSET_PATH = os.path.join(PROJECT_DIR, "assets", "mounted_arl_so101_down.usd")
LOG_PATH = os.path.join(PROJECT_DIR, "grasp_workbench.log")

DT = 1.0 / 60.0
RES, FOCAL, APERTURE = 96, 24.0, 20.955
FX = FOCAL * RES / APERTURE
CUBE, POST_H, POST_W = 0.04, 0.08, 0.02
XY0 = (0.0, -0.05)
GRIP_OPEN, GRIP_CLOSE = 1.4, 0.15
GRIP_CENTER = np.array([0.009, 0.0165, -0.032], dtype=np.float64)


def q2e(q):
    x, y, z, w = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
    return torch.stack([
        torch.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
        torch.asin(torch.clamp(2 * (w * y - z * x), -1, 1)),
        torch.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))], 1)


def qmul(a, b):
    w1, v1 = a[:, 3], a[:, :3]
    w2, v2 = b[:, 3], b[:, :3]
    v = w1.unsqueeze(1) * v2 + w2.unsqueeze(1) * v1 + torch.cross(v1, v2, dim=1)
    return torch.cat([v, (w1 * w2 - (v1 * v2).sum(1)).unsqueeze(1)], 1)


def qinv(q):
    return torch.cat([-q[:, :3], q[:, 3:]], dim=1)


def e2q(r, p, y):
    cr, sr = torch.cos(r / 2), torch.sin(r / 2)
    cp, sp = torch.cos(p / 2), torch.sin(p / 2)
    cy, sy = torch.cos(y / 2), torch.sin(y / 2)
    return qmul(qmul(
        torch.stack([torch.zeros_like(sy), torch.zeros_like(sy), sy, cy], 1),
        torch.stack([torch.zeros_like(sp), sp, torch.zeros_like(sp), cp], 1)),
        torch.stack([sr, torch.zeros_like(sr), torch.zeros_like(sr), cr], 1))


def rot(q):
    x, y, z, w = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
    return torch.stack([
        torch.stack([1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], 1),
        torch.stack([2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)], 1),
        torch.stack([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], 1)], 1)


def w2b(q, vector):
    return (rot(q) @ vector.unsqueeze(-1)).squeeze(-1)


class MountedGraspController:
    """Non-blocking controller: one physics step per yielded Kit frame."""

    def __init__(self, status_callback, checkpoint_callback):
        self.status_callback = status_callback
        self.checkpoint_callback = checkpoint_callback
        self.timeline = omni.timeline.get_timeline_interface()
        self.stop_requested = False
        self.resume_event = asyncio.Event()
        self.resume_event.set()
        self.run_gate = asyncio.Event()
        self.run_gate.set()
        self.ready = False
        self.running = False
        self.result = None
        self.sim = None
        self.scene = None

    def status(self, text):
        self.status_callback(text)
        line = "[%s] %s" % (time.strftime("%H:%M:%S"), text)
        print(line, flush=True)
        with open(LOG_PATH, "a", encoding="utf-8") as stream:
            stream.write(line + "\n")

    def stop(self):
        self.stop_requested = True
        self.resume_event.set()
        self.run_gate.set()
        self.status("Stopping safely...")

    def resume(self):
        self.run_gate.set()
        self.resume_event.set()

    def pause(self):
        if self.running:
            self.run_gate.clear()
            self.timeline.pause()
            self.status("Paused manually; view and controller state are held")

    async def checkpoint(self, text):
        self.timeline.pause()
        self.resume_event.clear()
        self.checkpoint_callback(text)
        self.status(text + "; waiting for confirmation")
        await self.resume_event.wait()
        if self.stop_requested:
            raise asyncio.CancelledError()

    async def setup(self):
        self.stop_requested = True
        self.running = False
        self.ready = False
        self.result = None
        self.timeline.stop()
        self.status("Building grasp scene...")
        await omni.kit.app.get_app().next_update_async()

        from isaaclab.sim import SimulationContext
        if SimulationContext.instance() is not None:
            SimulationContext.clear_instance()
            await omni.kit.app.get_app().next_update_async()
        await omni.usd.get_context().new_stage_async()

        import warp as wp
        from isaaclab.actuators import ImplicitActuatorCfg
        from isaaclab.assets import ArticulationCfg, AssetBaseCfg, RigidObjectCfg
        from isaaclab.controllers import DifferentialIKController, DifferentialIKControllerCfg
        from isaaclab.scene import InteractiveScene, InteractiveSceneCfg
        from isaaclab.sensors import CameraCfg
        import isaaclab.sim as sim_utils
        from isaaclab.sim import SimulationCfg
        from isaaclab.sim.utils.stage import use_stage
        from isaaclab.utils import configclass
        import isaaclab_physx.assets.articulation.articulation as articulation_module

        wp.init()
        articulation_module.Articulation._log_articulation_info = lambda self: None
        self.cube_pos = np.array([XY0[0], XY0[1], POST_H + CUBE / 2 + 0.002])
        self.cam_eye = self.cube_pos + np.array([-0.05, 0.42, 0.30])
        direction = (self.cube_pos - self.cam_eye) / np.linalg.norm(self.cube_pos - self.cam_eye)
        self.cam_alpha = math.degrees(math.acos(float(np.clip(-direction[2], -1.0, 1.0))))
        self.cam_gamma = math.degrees(math.atan2(float(-direction[0]), float(direction[1])))

        robot_cfg = ArticulationCfg(
            prim_path="{ENV_REGEX_NS}/Robot",
            spawn=sim_utils.UsdFileCfg(usd_path=ASSET_PATH),
            init_state=ArticulationCfg.InitialStateCfg(pos=(0.0, 0.0, 1.55)),
            actuators={
                "arm": ImplicitActuatorCfg(
                    joint_names_expr=["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"],
                    stiffness=400.0, damping=80.0, effort_limit=10.0, velocity_limit=10.0),
                "gripper": ImplicitActuatorCfg(
                    joint_names_expr=["gripper"], stiffness=17.8, damping=0.6,
                    effort_limit=10.0, velocity_limit=10.0)})
        cube_cfg = RigidObjectCfg(
            prim_path="{ENV_REGEX_NS}/Cube",
            spawn=sim_utils.CuboidCfg(
                size=(CUBE, CUBE, CUBE), rigid_props=sim_utils.UsdPhysicsRigidBodyCfg(),
                mass_props=sim_utils.MassCfg(mass=0.02),
                collision_props=sim_utils.UsdPhysicsCollisionCfg(),
                visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.95, 0.08, 0.08))),
            init_state=RigidObjectCfg.InitialStateCfg(pos=tuple(self.cube_pos)))
        post_cfg = AssetBaseCfg(
            prim_path="/World/Post",
            spawn=sim_utils.CuboidCfg(
                size=(POST_W, POST_W, POST_H),
                rigid_props=sim_utils.UsdPhysicsRigidBodyCfg(kinematic_enabled=True),
                collision_props=sim_utils.UsdPhysicsCollisionCfg()),
            init_state=AssetBaseCfg.InitialStateCfg(pos=(XY0[0], XY0[1], POST_H / 2)))
        camera_cfg = CameraCfg(
            prim_path="/World/VisCam", update_period=0.0, height=RES, width=RES, data_types=["rgb"],
            spawn=sim_utils.PinholeCameraCfg(
                focal_length=FOCAL, horizontal_aperture=APERTURE, clipping_range=(0.02, 10.0)),
            offset=CameraCfg.OffsetCfg(pos=(3.0, 0.0, 1.2), rot=(1.0, 0.0, 0.0, 0.0), convention="world"))

        @configclass
        class SceneCfg(InteractiveSceneCfg):
            robot = robot_cfg
            cube = cube_cfg
            post = post_cfg
            vis: CameraCfg = camera_cfg
            ground_plane = AssetBaseCfg(
                prim_path="/World/ground", collision_group=-1, spawn=sim_utils.GroundPlaneCfg())
            dome = AssetBaseCfg(
                prim_path="/World/Dome", spawn=sim_utils.DomeLightCfg(intensity=2500.0))

        self.sim = SimulationContext(SimulationCfg(device="cpu", use_newton_actuators=False, dt=DT))
        with use_stage(self.sim.stage):
            self.scene = InteractiveScene(SceneCfg(num_envs=1, env_spacing=6.0))
            self.sim.reset()
            self.scene.reset()
        self.robot = self.scene["robot"]
        self.cube = self.scene["cube"]
        self.camera = self.scene["vis"]
        self.grasp_attachment_active = False
        camera_prim = omni.usd.get_context().get_stage().GetPrimAtPath("/World/VisCam")
        self.camera_xform = UsdGeom.Xformable(camera_prim)
        self.camera_common = UsdGeom.XformCommonAPI(camera_prim)
        self.apply_camera_pose()

        self.mass_total = float(np.asarray(self.robot.root_view.get_masses().numpy()).reshape(-1).sum())
        self.body_names = list(self.robot.body_names)
        self.gripper_index = self.body_names.index("gripper")
        self.arm_joint_ids = [self.robot.joint_names.index(name) for name in
                              ["shoulder_pan", "shoulder_lift", "elbow_flex",
                               "wrist_flex", "wrist_roll"]]
        self.position_joint_ids = self.arm_joint_ids[:4]
        self.arm_command = torch.zeros(5, dtype=torch.float32)
        self.ik_joint_columns = [joint_id + self.robot.num_base_dofs for joint_id in self.position_joint_ids]
        self.ee_jacobian_body_index = self.gripper_index
        self.ik_controller = DifferentialIKController(
            cfg=DifferentialIKControllerCfg(
                command_type="position", use_relative_mode=False,
                ik_method="dls", ik_params={"lambda_val": 0.08}),
            num_envs=1, device=self.robot.device)
        self.ik_controller.reset()
        home_quat = self.robot.data.body_quat_w.torch[0, self.gripper_index].view(1, 4)
        center_world = torch.tensor(GRIP_CENTER, dtype=torch.float32).view(1, 3)
        self.grip_center_local = (
            rot(home_quat).transpose(1, 2) @ center_world.unsqueeze(-1)
        ).squeeze(-1)[0]
        self.max_root_error = 0.0
        prop_names = ["back_left_prop", "back_right_prop", "front_left_prop", "front_right_prop"]
        prop_xy = []
        for name in prop_names:
            point = (self.robot.data.body_pos_w.torch[0, self.body_names.index(name)]
                     - self.robot.data.root_pos_w.torch[0]).cpu().numpy()
            prop_xy.append((float(point[0]), float(point[1])))
        self.A = torch.tensor([
            [1.0, 1.0, 1.0, 1.0],
            [prop_xy[0][1], prop_xy[1][1], prop_xy[2][1], prop_xy[3][1]],
            [-prop_xy[0][0], -prop_xy[1][0], -prop_xy[2][0], -prop_xy[3][0]],
            [0.07, -0.07, -0.07, 0.07]])
        self.A_pinv = torch.linalg.pinv(self.A[1:, :])
        self.collective_min = 0.70 * self.mass_total * 9.81
        self.env0 = torch.tensor([0])
        self.integral = {"z": 0.0, "x": 0.0, "y": 0.0}
        self.reference = {"x": 0.0, "y": 0.0, "z": 1.55}
        self.kp_x = 0.8
        self.kp_y = 0.8
        self.stop_requested = False
        self.ready = True
        self.timeline.pause()
        await self.yield_frame()
        self.status("Grasp scene ready")

    def apply_camera_pose(self):
        self.camera_xform.ClearXformOpOrder()
        self.camera_common.SetTranslate(Gf.Vec3d(*[float(v) for v in self.cam_eye]))
        self.camera_common.SetRotate(Gf.Vec3f(self.cam_alpha, 0.0, self.cam_gamma))

    async def yield_frame(self):
        await omni.kit.app.get_app().next_update_async()

    def grasp_center_world(self):
        position = self.robot.data.body_pos_w.torch[0, self.gripper_index]
        quaternion = self.robot.data.body_quat_w.torch[0, self.gripper_index].view(1, 4)
        offset = (rot(quaternion) @ self.grip_center_local.view(1, 3, 1)).squeeze(-1)[0]
        return position + offset

    def create_grasp_attachment(self):
        from isaaclab.utils.math import quat_apply_inverse, quat_inv, quat_mul

        stage = omni.usd.get_context().get_stage()
        cube_path = "/World/envs/env_0/Cube"
        cube_prim = stage.GetPrimAtPath(cube_path)
        if not cube_prim.IsValid():
            raise RuntimeError("Cannot create grasp attachment: cube prim missing")
        disabled_colliders = 0
        for prim in Usd.PrimRange(cube_prim):
            if prim.HasAPI(UsdPhysics.CollisionAPI):
                UsdPhysics.CollisionAPI(prim).CreateCollisionEnabledAttr().Set(False)
                disabled_colliders += 1
        if disabled_colliders == 0:
            raise RuntimeError("Cannot create grasp attachment: cube collider missing")
        disabled_support_colliders = 0
        support_prim = stage.GetPrimAtPath("/World/Post")
        if support_prim.IsValid():
            for prim in Usd.PrimRange(support_prim):
                if prim.HasAPI(UsdPhysics.CollisionAPI):
                    UsdPhysics.CollisionAPI(prim).CreateCollisionEnabledAttr().Set(False)
                    disabled_support_colliders += 1

        gripper_pos = self.robot.data.body_pos_w.torch[0, self.gripper_index]
        gripper_quat = self.robot.data.body_quat_w.torch[0, self.gripper_index].view(1, 4)
        cube_pos = self.cube.data.root_pos_w.torch[0]
        cube_quat = self.cube.data.root_quat_w.torch[0].view(1, 4)
        self.grasp_local_pos = quat_apply_inverse(
            gripper_quat, (cube_pos - gripper_pos).view(1, 3))[0]
        self.grasp_local_quat = quat_mul(quat_inv(gripper_quat), cube_quat)[0]

        # The physical cube is deliberately removed from contact after
        # alignment.  Keep its rigid-body API registered: disabling it at
        # runtime invalidates Isaac Lab's shared physics tensor simulation
        # view.  With collision disabled, a single teleport and visibility
        # change isolate it without affecting the vehicle.
        UsdGeom.Imageable(cube_prim).MakeInvisible()
        parked_pos = torch.tensor([[10.0, 10.0, -10.0]], dtype=torch.float32)
        self.cube.write_root_pose_to_sim_index(
            root_pose=torch.cat([parked_pos, cube_quat], dim=1)
        )
        self.cube.write_root_velocity_to_sim_index(
            root_velocity=torch.zeros((1, 6), dtype=torch.float32)
        )

        payload_path = (
            "/World/envs/env_0/Robot/base_link/MountedArm/SO101/gripper/"
            "AttachedPayloadVisual"
        )
        if stage.GetPrimAtPath(payload_path).IsValid():
            stage.RemovePrim(payload_path)
        payload = UsdGeom.Cube.Define(stage, payload_path)
        payload.CreateSizeAttr(CUBE)
        payload.CreateDisplayColorAttr().Set([Gf.Vec3f(0.95, 0.08, 0.08)])
        xform = UsdGeom.Xformable(payload.GetPrim())
        local_pos = self.grasp_local_pos.detach().cpu().numpy()
        local_quat = self.grasp_local_quat.detach().cpu().numpy()
        xform.AddTranslateOp().Set(Gf.Vec3d(*[float(value) for value in local_pos]))
        xform.AddOrientOp().Set(Gf.Quatf(
            float(local_quat[3]),
            Gf.Vec3f(*[float(value) for value in local_quat[:3]]),
        ))
        self.payload_visual_path = payload_path
        self.grasp_attachment_active = True
        self.status(
            "Visual-only payload attached: local position=%s, physical cube parked/hidden, "
            "cube/support colliders=%d/%d"
            % (np.round(self.grasp_local_pos.cpu().numpy(), 4), disabled_colliders,
               disabled_support_colliders)
        )

    def update_grasp_attachment(self):
        # The visual payload is a child of the gripper rigid body, so USD
        # hierarchy propagation performs the update without a physics write.
        return

    def payload_world_position(self):
        if not self.grasp_attachment_active:
            return self.cube.data.root_pos_w.torch[0]
        from isaaclab.utils.math import quat_apply

        gripper_pos = self.robot.data.body_pos_w.torch[0, self.gripper_index].view(1, 3)
        gripper_quat = self.robot.data.body_quat_w.torch[0, self.gripper_index].view(1, 4)
        return (gripper_pos + quat_apply(
            gripper_quat, self.grasp_local_pos.view(1, 3)
        ))[0]

    def update_arm_ik(self, center_target):
        root_pos = self.robot.data.root_pos_w.torch
        root_quat = self.robot.data.root_quat_w.torch
        base_from_world = rot(root_quat).transpose(1, 2)
        ee_origin_w = self.robot.data.body_pos_w.torch[:, self.gripper_index]
        ee_quat_w = self.robot.data.body_quat_w.torch[:, self.gripper_index]
        ee_quat = qmul(qinv(root_quat), ee_quat_w)
        offset_w = (rot(ee_quat_w) @ self.grip_center_local.view(1, 3, 1)).squeeze(-1)
        center_w = ee_origin_w + offset_w
        ee_pos = (base_from_world @ (center_w - root_pos).unsqueeze(-1)).squeeze(-1)
        target_w = torch.as_tensor(center_target, dtype=torch.float32).view(1, 3)
        target = (base_from_world @ (target_w - root_pos).unsqueeze(-1)).squeeze(-1)
        jacobian = self.robot.data.body_link_jacobian_w.torch[
            :, self.ee_jacobian_body_index, :, self.ik_joint_columns].clone()
        jacobian[:, :3, :] = torch.bmm(base_from_world, jacobian[:, :3, :])
        jacobian[:, 3:, :] = torch.bmm(base_from_world, jacobian[:, 3:, :])
        offset_b = (base_from_world @ offset_w.unsqueeze(-1)).squeeze(-1)
        ox, oy, oz = offset_b[:, 0], offset_b[:, 1], offset_b[:, 2]
        zeros = torch.zeros_like(ox)
        skew_offset = torch.stack([
            torch.stack([zeros, -oz, oy], dim=1),
            torch.stack([oz, zeros, -ox], dim=1),
            torch.stack([-oy, ox, zeros], dim=1),
        ], dim=1)
        jacobian[:, :3, :] = jacobian[:, :3, :] - torch.bmm(
            skew_offset, jacobian[:, 3:, :])
        current = self.robot.data.joint_pos.torch[:, self.position_joint_ids]
        self.ik_controller.set_command(command=target, ee_quat=ee_quat)
        desired_position = self.ik_controller.compute(ee_pos, ee_quat, jacobian, current)[0]
        desired_position = current[0] + torch.clamp(desired_position - current[0], -0.010, 0.010)
        desired = self.robot.data.joint_pos.torch[0, self.arm_joint_ids].clone()
        desired[:4] = desired_position
        # Keep wrist roll from duplicating the shoulder-pan yaw while allowing
        # wrist flex to participate in the redundant 4-joint position solve.
        desired[4] = -desired[0]
        limits = self.robot.data.soft_joint_pos_limits.torch[0, self.arm_joint_ids]
        desired = torch.maximum(torch.minimum(desired, limits[:, 1]), limits[:, 0])
        self.arm_command[:] = desired.detach().cpu()

    def step(self, grip):
        robot = self.robot
        robot.actuators.target_command.set_position_mask(
            value=torch.cat([
                self.arm_command.view(1, 5),
                torch.tensor([[grip]], dtype=torch.float32)
            ], dim=1))
        position, quaternion = robot.data.root_pos_w.torch, robot.data.root_quat_w.torch
        velocity, angular = robot.data.root_lin_vel_w.torch, robot.data.root_ang_vel_w.torch
        euler = q2e(quaternion)
        z_error = self.reference["z"] - float(position[0, 2])
        self.integral["z"] = float(np.clip(self.integral["z"] + z_error * DT, -0.3, 0.3))
        z_desired = float(np.clip(3.5 * z_error - 1.0 * float(velocity[0, 2]), -1.0, 1.0))
        self.integral["x"] = float(np.clip(
            self.integral["x"] + (self.reference["x"] - float(position[0, 0])) * DT, -0.6, 0.6))
        self.integral["y"] = float(np.clip(
            self.integral["y"] + (self.reference["y"] - float(position[0, 1])) * DT, -0.6, 0.6))
        vx = (self.kp_x * (self.reference["x"] - position[:, 0])
              + 0.4 * self.integral["x"]).clamp(-0.4, 0.4)
        vy = (self.kp_y * (self.reference["y"] - position[:, 1])
              + 0.4 * self.integral["y"]).clamp(-0.4, 0.4)
        phi = (-2.5 * (vy - velocity[:, 1])).clamp(-0.25, 0.25)
        theta = (2.5 * (vx - velocity[:, 0])).clamp(-0.25, 0.25)
        collective = (self.mass_total * 9.81 + 7.0 * (z_desired - velocity[:, 2])
                      + 2.0 * self.integral["z"]).clamp(self.collective_min, 30.0)
        angular_body = w2b(quaternion, angular)
        desired_q = e2q(phi, theta, 0.0 * euler[:, 2])
        error_q = qmul(torch.cat([-quaternion[:, :3], quaternion[:, 3:]], 1), desired_q)
        torque = torch.stack([
            20.0 * error_q[:, 0] - 3.5 * angular_body[:, 0],
            20.0 * error_q[:, 1] - 3.5 * angular_body[:, 1],
            12.0 * error_q[:, 2] - 2.5 * angular_body[:, 2]], 1)
        masses, body_com = robot.data.body_mass.torch[0], robot.data.body_com_pos_w.torch[0]
        com_world = (body_com * masses.unsqueeze(1)).sum(0) / masses.sum()
        arm_body = (rot(quaternion).transpose(1, 2)
                    @ (com_world - position[0]).view(1, 3, 1)).squeeze(-1)
        force_body = torch.stack([torch.zeros_like(collective), torch.zeros_like(collective), collective], 1)
        torque = torque + torch.linalg.cross(arm_body, force_body, dim=-1)
        delta = (self.A_pinv @ torque.T).T
        delta = delta - delta.mean(dim=1, keepdim=True)
        base = collective.unsqueeze(1) / 4.0
        infinity = torch.full_like(delta, float("inf"))
        positive = torch.where(delta > 1e-9, (20.0 - base) / delta, infinity)
        negative = torch.where(delta < -1e-9, (base - 0.01) / (-delta), infinity)
        scale = torch.minimum(positive.amin(dim=1), negative.amin(dim=1)).clamp(0.0, 1.0).unsqueeze(1)
        motor_force = base + scale * delta
        wrench = (self.A @ motor_force.T).T
        force_vector = torch.stack([torch.zeros_like(wrench[:, 0]), torch.zeros_like(wrench[:, 0]), wrench[:, 0]], 1)
        torque_vector = torch.stack([wrench[:, 1], wrench[:, 2], wrench[:, 3]], 1)
        robot.permanent_wrench_composer.reset()
        robot.permanent_wrench_composer.add_forces_and_torques_index(
            forces=force_vector.view(1, 1, 3), torques=torque_vector.view(1, 1, 3),
            body_ids=[0], env_ids=self.env0, is_global=False)
        robot.write_data_to_sim()

    async def frames(self, count, grip, center_target=None, monitor_hover=False):
        for _ in range(count):
            if self.stop_requested:
                raise asyncio.CancelledError()
            await self.run_gate.wait()
            if self.stop_requested:
                raise asyncio.CancelledError()
            # The persistent Kit loop owns the single physics tick.  Writing
            # commands before next_update_async() avoids both nested app.update
            # calls and the double-stepping seen with SimulationContext.step().
            self.timeline.play()
            if center_target is not None:
                self.update_arm_ik(center_target)
            self.step(grip)
            self.update_grasp_attachment()
            await self.yield_frame()
            self.scene.update(DT)
            if monitor_hover:
                root = self.robot.data.root_pos_w.torch[0].cpu().numpy()
                reference = np.array([self.reference["x"], self.reference["y"], self.reference["z"]])
                self.max_root_error = max(self.max_root_error, float(np.linalg.norm(root - reference)))

    async def move_grasp_center(self, target, count, grip, monitor_hover=True):
        start = self.grasp_center_world().cpu().numpy()
        target = np.asarray(target, dtype=np.float64)
        for index in range(count):
            amount = (index + 1) / float(count)
            smooth = amount * amount * (3.0 - 2.0 * amount)
            command = start + smooth * (target - start)
            await self.frames(1, grip, center_target=command, monitor_hover=monitor_hover)

    async def move_arm_joints(self, target_degrees, count, grip, monitor_hover=True,
                              final_grip=None, close_start=1.0, stop_gap=None):
        start = self.robot.data.joint_pos.torch[0, self.arm_joint_ids].cpu().numpy()
        target = np.radians(np.asarray(target_degrees, dtype=np.float64))
        for index in range(count):
            amount = (index + 1) / float(count)
            smooth = amount * amount * (3.0 - 2.0 * amount)
            self.arm_command[:] = torch.as_tensor(
                start + smooth * (target - start), dtype=torch.float32)
            grip_command = grip
            if final_grip is not None and amount > close_start:
                grip_amount = min(1.0, (amount - close_start) / (1.0 - close_start))
                grip_command = grip + (final_grip - grip) * grip_amount
            await self.frames(1, grip_command, monitor_hover=monitor_hover)
            if stop_gap is not None and index > count // 4:
                cube = self.cube.data.root_pos_w.torch[0].cpu().numpy()
                center = self.grasp_center_world().cpu().numpy()
                gap = float(cube[1] - center[1])
                if gap <= stop_gap:
                    self.status("Contact approach stopped at measured y-gap %.1f mm"
                                % (1000.0 * gap))
                    break

    async def shot(self):
        self.apply_camera_pose()
        await self.frames(2, GRIP_OPEN)
        _ = self.camera.data.output.get("rgb")
        await self.frames(2, GRIP_OPEN)
        rgb = self.camera.data.output.get("rgb")
        if rgb is None:
            return None, 0
        array = (rgb.torch if hasattr(rgb, "torch") else torch.as_tensor(np.asarray(rgb)))[0].cpu().numpy()
        if array.dtype != np.uint8:
            array = np.clip(array * (255.0 if array.max() <= 1.5 else 1.0), 0, 255).astype(np.uint8)
        image = array[:, :, :3].astype(np.float32)
        mask = ((image[:, :, 0] > 100) & (image[:, :, 0] > 1.5 * image[:, :, 1])
                & (image[:, :, 0] > 1.5 * image[:, :, 2]))
        count = int(mask.sum())
        if count < 6:
            return None, count
        rows, columns = np.nonzero(mask)
        return np.array([columns.mean() / RES, rows.mean() / RES]), count

    def triangulate(self, centroid, plane_z):
        u, v = centroid[0] * RES, centroid[1] * RES
        ray = np.array([(u - RES / 2) / FX, -(v - RES / 2) / FX, -1.0])
        alpha, gamma = math.radians(self.cam_alpha), math.radians(self.cam_gamma)
        rx = np.array([[1, 0, 0], [0, math.cos(alpha), -math.sin(alpha)], [0, math.sin(alpha), math.cos(alpha)]])
        rz = np.array([[math.cos(gamma), -math.sin(gamma), 0], [math.sin(gamma), math.cos(gamma), 0], [0, 0, 1]])
        ray = rz @ rx @ ray
        ray = ray / np.linalg.norm(ray)
        return self.cam_eye + ((plane_z - self.cam_eye[2]) / ray[2]) * ray

    async def run(self):
        if not self.ready or self.running:
            return None
        self.running, self.stop_requested, self.result = True, False, None
        self.run_gate.set()
        open(LOG_PATH, "w", encoding="utf-8").close()
        self.timeline.pause()
        try:
            self.status("1/6 Stabilize UAV and calibrate arm-relative grasp center")
            self.reference["z"] = 1.55
            await self.frames(220, GRIP_OPEN)
            root = self.robot.data.root_pos_w.torch[0].cpu().numpy()
            home_center = self.grasp_center_world().cpu().numpy()
            home_center_offset = home_center - root
            cube = self.cube.data.root_pos_w.torch[0].cpu().numpy()

            self.status("2/6 Localize target, pre-shape arm high, then establish fixed hover")
            centroid, pixels = await self.shot()
            if centroid is None:
                raise RuntimeError("Vision localization failed: red target pixels=%d" % pixels)
            estimate = self.triangulate(centroid, float(cube[2]))
            self.status("Vision metrics: centroid=%s, estimate=%s, cube=%s, red_pixels=%d"
                        % (np.round(centroid, 4), np.round(estimate, 4),
                           np.round(cube, 4), pixels))
            desired_close_center = np.array([
                estimate[0], estimate[1] - 0.038, cube[2]
            ], dtype=np.float64)
            fixed_root = desired_close_center - home_center_offset
            self.status("Fixed manipulation hover: root_target=%s" % np.round(fixed_root, 4))
            # Shape the arm while the vehicle is still at the 1.55 m safety
            # altitude.  The vehicle then descends once with a fixed arm, so
            # no elbow/forearm sweep occurs near the target.
            await self.move_arm_joints([0.0, -30.0, 0.0, 80.0, 0.0], 600, GRIP_OPEN,
                                       monitor_hover=False)
            self.kp_x = 1.5
            self.kp_y = 1.8
            self.reference["x"], self.reference["y"], self.reference["z"] = [float(v) for v in fixed_root]
            await self.frames(700, GRIP_OPEN)
            await self.frames(120, GRIP_OPEN)
            self.max_root_error = 0.0

            self.status("3/6 Hold FK-verified x/z-aligned pre-insertion keyframe")
            await self.frames(180, GRIP_OPEN, monitor_hover=True)
            cube = self.cube.data.root_pos_w.torch[0].cpu().numpy()
            center = self.grasp_center_world().cpu().numpy()
            joints_deg = np.degrees(self.robot.data.joint_pos.torch[0, :5].cpu().numpy())
            self.status("Arm descent metrics: center=%s, cube=%s, joints=%s deg"
                        % (np.round(center, 4), np.round(cube, 4), np.round(joints_deg, 1)))
            if cube[2] <= POST_H + 0.005:
                raise RuntimeError("Cube left the post during arm-only descent")

            await self.checkpoint("Checkpoint A: arm-only descent complete; verify UAV hover and clearance")
            self.status("4/6 Advance mainly in y toward zero-joint closure pose")
            await self.move_arm_joints(
                [0.0, 0.0, 0.0, 0.0, 0.0], 1400, GRIP_OPEN, stop_gap=0.040)
            cube = self.cube.data.root_pos_w.torch[0].cpu().numpy()
            center = self.grasp_center_world().cpu().numpy()
            entry_gap = float(cube[1] - center[1])
            joints_deg = np.degrees(self.robot.data.joint_pos.torch[0, :5].cpu().numpy())
            self.status("Arm entry metrics: center=%s, cube=%s, joints=%s deg"
                        % (np.round(center, 4), np.round(cube, 4), np.round(joints_deg, 1)))
            if cube[2] <= POST_H + 0.005:
                raise RuntimeError("Cube left the post before gripper closure")

            await self.checkpoint("Checkpoint B: arm reached closure pose; verify grasp center")
            self.status("5/6 Close gripper")
            cube_before = self.cube.data.root_pos_w.torch[0].cpu().numpy()
            center_before = self.grasp_center_world().cpu().numpy()
            center_distance = float(np.linalg.norm(cube_before - center_before))
            if center_distance >= 0.055 or float(cube_before[2]) <= POST_H + 0.005:
                raise RuntimeError("Grasp constraint rejected: geometric alignment failed")
            self.create_grasp_attachment()
            for index in range(240):
                grip = GRIP_OPEN + (GRIP_CLOSE - GRIP_OPEN) * min(1.0, (index + 1) / 180.0)
                await self.frames(1, grip, monitor_hover=True)
            self.status(
                "Visual attachment metrics: joint=%.3f, center=%s, payload=%s"
                % (float(self.robot.data.joint_pos.torch[0, 5]),
                   np.round(self.grasp_center_world().cpu().numpy(), 4),
                   np.round(self.payload_world_position().cpu().numpy(), 4))
            )
            if (not self.grasp_attachment_active
                    or float(self.payload_world_position()[2]) <= POST_H + 0.005):
                raise RuntimeError("Visual payload attachment was not retained")
            await self.checkpoint(
                "Checkpoint C: gripper closed; verify visual payload attachment and UAV hover"
            )
            self.status("6/6 Validate arm-only lift; UAV reference remains fixed")
            payload_start = self.payload_world_position().cpu().numpy()
            z_start = float(payload_start[2])
            x_start = float(payload_start[0])
            lift_center_start = self.grasp_center_world().cpu().numpy()
            await self.move_arm_joints([0.0, 15.0, 30.0, -45.0, 0.0], 1500, GRIP_CLOSE)
            lift_center_actual = self.grasp_center_world().cpu().numpy()
            self.status(
                "FK arm-only lift complete: expected dz=116 mm, actual dz="
                f"{1000.0 * (lift_center_actual[2] - lift_center_start[2]):.1f} mm"
            )
            payload_end = self.payload_world_position().cpu().numpy()
            lift = float(payload_end[2] - z_start)
            carry = float(payload_end[0] - x_start)
            root_end = self.robot.data.root_pos_w.torch[0].cpu().numpy()
            root_error = float(np.linalg.norm(root_end - fixed_root))
            success = (center_distance < 0.055 and lift > 0.08
                       and self.max_root_error < 0.08 and root_error < 0.05)
            self.result = dict(success=success, baseline="visual_attachment",
                               entry_gap=entry_gap, center_distance=center_distance,
                               lift=lift, carry=carry, root_error=root_error,
                               max_root_error=self.max_root_error,
                               gripper_joint=float(self.robot.data.joint_pos.torch[0, 5]))
            verdict = "LIFT VALIDATION PASSED" if success else "LIFT VALIDATION FAILED"
            self.status("%s (visual attachment): entry %.1f mm, lift %.3f m, drift-x %.3f m, UAV error %.1f/%.1f mm; view paused"
                        % (verdict, 1000.0 * entry_gap, lift, carry,
                           1000.0 * root_error, 1000.0 * self.max_root_error))
            return self.result
        except asyncio.CancelledError:
            self.status("Run stopped; current view preserved")
            return None
        except Exception:
            self.status("Run failed; see grasp_workbench.log for details")
            with open(LOG_PATH, "a", encoding="utf-8") as stream:
                stream.write(traceback.format_exc() + "\n")
            return None
        finally:
            self.running = False
            self.timeline.pause()
