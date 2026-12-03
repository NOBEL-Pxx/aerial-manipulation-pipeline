import asyncio
import csv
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
# 2026-11-05 实测修正：原 down 资产挂载为 Rx(180°)，实测手指朝上（指方向 z=+0.81），
# 几何上不可能抓取桌面/柱上的物体。改用 Ry(180°) 变体，实测指方向 z=-0.985（朝下）。
ASSET_PATH = os.path.join(PROJECT_DIR, "assets", "mounted_arl_so101_ry180.usd")
LOG_PATH = os.path.join(PROJECT_DIR, "grasp_workbench.log")

DT = 1.0 / 60.0
RES, FOCAL, APERTURE = 96, 24.0, 20.955
FX = FOCAL * RES / APERTURE
CUBE, POST_H, POST_W = 0.04, 0.08, 0.02
XY0 = (0.0, -0.05)
GRIP_OPEN, GRIP_CLOSE = 1.4, 0.15
# 2026-11-05 实测修正：GRIP_CENTER 是"夹持中心相对 gripper 刚体"的局部偏移。
# 旧值 (0.009, 0.0165, -0.032) 是在手指朝上的旧资产上标定的（y 分量符号相反、量级偏小）。
# 实测（ry180 资产、关节零位、grip=1.4 张开）：
#   动指指尖   rel_root = (-0.0594, -0.2869, -0.3329)
#   固定指尖   rel_root = (-0.0406, -0.3825, -0.2319)
#   gripper 体 rel_root = (-0.0406, -0.2775, -0.2319)
#   两指尖间距 = 0.1403 m
#   中点 - gripper 体 = (-0.0094, -0.0572, -0.0505)
GRIP_CENTER = np.array([-0.0094, -0.0572, -0.0505], dtype=np.float64)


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

    def __init__(self, status_callback, checkpoint_callback, control_mode="dcc_v1"):
        self.status_callback = status_callback
        self.checkpoint_callback = checkpoint_callback
        if control_mode not in ("baseline", "dcc_v1", "com_allocator_v1"):
            raise ValueError("Unknown control mode: %s" % control_mode)
        self.control_mode = control_mode
        self.log_path = os.path.join(
            PROJECT_DIR, "grasp_workbench_%s.log" % control_mode)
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
        self.current_phase = 0
        self.telemetry_rows = []

    @property
    def mode_label(self):
        return {
            "baseline": "Baseline",
            "dcc_v1": "DCC v1",
            "com_allocator_v1": "CoM Allocator v1",
        }[self.control_mode]

    @property
    def uses_dcc(self):
        return self.control_mode != "baseline"

    @property
    def uses_com_allocator(self):
        return self.control_mode == "com_allocator_v1"

    def status(self, text):
        if text and len(text) >= 3 and text[0:1] in "123456" and text[1:3] == "/6":
            self.current_phase = int(text[0])
        self.status_callback(text)
        line = "[%s] %s" % (time.strftime("%H:%M:%S"), text)
        print(line, flush=True)
        with open(self.log_path, "a", encoding="utf-8") as stream:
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
                size=(CUBE, CUBE, CUBE),
                rigid_props=sim_utils.UsdPhysicsRigidBodyCfg(
                    kinematic_enabled=self.uses_com_allocator),
                mass_props=sim_utils.MassCfg(mass=0.02),
                collision_props=sim_utils.UsdPhysicsCollisionCfg(
                    collision_enabled=not self.uses_com_allocator),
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
        self.sum_root_error_sq = 0.0
        self.hover_sample_count = 0
        self.max_attitude_error = 0.0
        self.motor_saturation_frames = 0
        self.motor_reserve_frames = 0
        self.sum_allocation_error_sq = 0.0
        self.max_allocation_error = 0.0
        self.allocation_sample_count = 0
        self.allocation_debug_count = 0
        self.min_motor_margin = float("inf")
        self.last_motor_scale = 1.0
        self.last_motor_min = 0.0
        self.last_motor_max = 0.0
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
        self.prop_xy = torch.tensor(prop_xy, dtype=torch.float32)
        self.previous_motor_force = torch.full((4,), self.mass_total * 9.81 / 4.0)
        self.collective_min = 0.70 * self.mass_total * 9.81
        self.env0 = torch.tensor([0])
        self.integral = {"z": 0.0, "x": 0.0, "y": 0.0}
        self.reference = {"x": 0.0, "y": 0.0, "z": 1.55}
        self.kp_x = 0.8
        self.kp_y = 0.8
        # DCC v1 estimates the joint-induced linear/angular momentum about the
        # UAV root.  Its derivative is the external wrench required to keep
        # the root stationary while the arm moves.  The filters, slew limits,
        # and clamps are deliberately conservative for the first A/B test.
        self.dcc_force_gain = 1.0
        self.dcc_torque_gain = 0.85
        self.dcc_filter_alpha = DT / (0.10 + DT)
        self.dcc_force_limit = torch.tensor([2.5, 2.5, 2.0], dtype=torch.float32)
        self.dcc_torque_limit = torch.tensor([0.70, 0.70, 0.35], dtype=torch.float32)
        self.dcc_force_slew = torch.tensor([0.12, 0.12, 0.10], dtype=torch.float32)
        self.dcc_torque_slew = torch.tensor([0.035, 0.035, 0.020], dtype=torch.float32)
        self.dcc_prev_momentum = None
        self.dcc_prev_angular_momentum = None
        self.dcc_force_world = torch.zeros(3, dtype=torch.float32)
        self.dcc_torque_world = torch.zeros(3, dtype=torch.float32)
        self.max_dcc_force = 0.0
        self.max_dcc_torque = 0.0
        self.stop_requested = False
        self.ready = True
        self.timeline.pause()
        await self.yield_frame()
        self.reset_dcc_state()
        self.status("Grasp scene ready (%s controller)" % self.mode_label)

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
        if not self.uses_com_allocator:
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

    def internal_momentum(self):
        """Return joint-induced linear and angular momentum in the world frame.

        Rigid translation and rotation of the complete vehicle are removed, so
        differentiating these quantities does not duplicate the feedback loop.
        Angular momentum includes both orbital and each link's spin inertia.
        """
        data = self.robot.data
        masses = data.body_mass.torch[0]
        com_pos = data.body_com_pos_w.torch[0]
        com_vel = data.body_com_vel_w.torch[0]
        inertia_world = data.body_inertia.torch[0].reshape(-1, 3, 3)

        base_pos = com_pos[0]
        base_linear = com_vel[0, :3]
        base_angular = com_vel[0, 3:]
        radius = com_pos - base_pos
        rigid_linear = base_linear.unsqueeze(0) + torch.linalg.cross(
            base_angular.unsqueeze(0).expand_as(radius), radius, dim=-1)
        relative_linear = com_vel[:, :3] - rigid_linear
        relative_angular = com_vel[:, 3:] - base_angular.unsqueeze(0)

        link_linear_momentum = masses.unsqueeze(1) * relative_linear
        linear_momentum = link_linear_momentum.sum(0)
        orbital = torch.linalg.cross(radius, link_linear_momentum, dim=-1).sum(0)
        spin = torch.bmm(inertia_world, relative_angular.unsqueeze(-1)).squeeze(-1).sum(0)
        return linear_momentum, orbital + spin

    def reset_dcc_state(self):
        momentum, angular_momentum = self.internal_momentum()
        self.dcc_prev_momentum = momentum.detach().clone()
        self.dcc_prev_angular_momentum = angular_momentum.detach().clone()
        self.dcc_force_world.zero_()
        self.dcc_torque_world.zero_()
        self.max_dcc_force = 0.0
        self.max_dcc_torque = 0.0

    def reset_hover_metrics(self):
        self.max_root_error = 0.0
        self.sum_root_error_sq = 0.0
        self.hover_sample_count = 0
        self.max_attitude_error = 0.0
        self.motor_saturation_frames = 0
        self.motor_reserve_frames = 0
        self.sum_allocation_error_sq = 0.0
        self.max_allocation_error = 0.0
        self.allocation_sample_count = 0
        self.min_motor_margin = float("inf")
        self.max_dcc_force = 0.0
        self.max_dcc_torque = 0.0
        self.telemetry_rows = []

    def update_dcc(self):
        if not self.uses_dcc:
            return self.dcc_force_world.zero_(), self.dcc_torque_world.zero_()

        momentum, angular_momentum = self.internal_momentum()
        raw_force = (momentum - self.dcc_prev_momentum) / DT
        raw_torque = (angular_momentum - self.dcc_prev_angular_momentum) / DT
        self.dcc_prev_momentum = momentum.detach().clone()
        self.dcc_prev_angular_momentum = angular_momentum.detach().clone()

        force_target = torch.maximum(torch.minimum(
            self.dcc_force_gain * raw_force, self.dcc_force_limit), -self.dcc_force_limit)
        torque_target = torch.maximum(torch.minimum(
            self.dcc_torque_gain * raw_torque, self.dcc_torque_limit), -self.dcc_torque_limit)
        filtered_force = self.dcc_force_world + self.dcc_filter_alpha * (
            force_target - self.dcc_force_world)
        filtered_torque = self.dcc_torque_world + self.dcc_filter_alpha * (
            torque_target - self.dcc_torque_world)
        self.dcc_force_world += torch.maximum(torch.minimum(
            filtered_force - self.dcc_force_world, self.dcc_force_slew), -self.dcc_force_slew)
        self.dcc_torque_world += torch.maximum(torch.minimum(
            filtered_torque - self.dcc_torque_world, self.dcc_torque_slew), -self.dcc_torque_slew)
        self.max_dcc_force = max(self.max_dcc_force, float(torch.linalg.norm(self.dcc_force_world)))
        self.max_dcc_torque = max(self.max_dcc_torque, float(torch.linalg.norm(self.dcc_torque_world)))
        return self.dcc_force_world, self.dcc_torque_world

    async def transition_reference(self, target, count, grip):
        """Jerk-limited quintic reference transition used only by DCC v1."""
        start = np.array([self.reference[axis] for axis in ("x", "y", "z")])
        target = np.asarray(target, dtype=np.float64)
        for index in range(count):
            amount = (index + 1) / float(count)
            smooth = amount ** 3 * (10.0 - 15.0 * amount + 6.0 * amount * amount)
            command = start + smooth * (target - start)
            self.reference.update(zip(("x", "y", "z"), [float(value) for value in command]))
            await self.frames(1, grip)

    async def settle_hover(self, grip, max_frames=720, required_frames=120):
        """Wait for a repeatable A/B initial condition before metrics begin."""
        stable_frames = 0
        for index in range(max_frames):
            await self.frames(1, grip)
            root = self.robot.data.root_pos_w.torch[0]
            target = torch.tensor(
                [self.reference[axis] for axis in ("x", "y", "z")],
                dtype=torch.float32)
            error = float(torch.linalg.norm(root - target))
            speed = float(torch.linalg.norm(self.robot.data.root_lin_vel_w.torch[0]))
            if error < 0.005 and speed < 0.020:
                stable_frames += 1
                if stable_frames >= required_frames:
                    self.status(
                        "DCC v1 hover gate passed after %d frames: error %.1f mm, speed %.1f mm/s"
                        % (index + 1, 1000.0 * error, 1000.0 * speed))
                    return
            else:
                stable_frames = 0
        self.status(
            "DCC v1 hover gate reached timeout: error %.1f mm, speed %.1f mm/s"
            % (1000.0 * error, 1000.0 * speed))

    def allocate_com_constrained(self, collective, torque_com, com_body):
        """Allocate thrust about the online system CoM with motor reserve.

        First solve the zero-attitude-torque hover bias exactly using the live
        articulated-system CoM.  Dynamic attitude/DCC torque is then allocated
        as one direction and uniformly scaled only when a motor bound would be
        crossed.  Preserving that direction is essential: a weighted wrench
        projection can reverse the effective attitude correction near a box
        constraint and destabilize the vehicle.

        The 0.05 N reserve is deliberately modest.  It removes chatter at the
        simulator's 0.01 N hard floor while retaining nearly all of the useful
        thrust range.  Collective thrust and the static CoM moment remain exact;
        only the magnitude of the requested dynamic torque can be reduced.
        """
        allocation = self.A.clone()
        allocation[1, :] = self.prop_xy[:, 1] - com_body[1]
        allocation[2, :] = -(self.prop_xy[:, 0] - com_body[0])
        desired = torch.cat([collective.view(1), torque_com.view(3)])

        reserve = 0.05
        upper = 20.0
        hover_wrench = torch.zeros(4, dtype=torch.float32)
        hover_wrench[0] = collective[0]
        hover_motor = torch.linalg.solve(allocation, hover_wrench)

        # A physically valid static CoM must lie inside the rotor support
        # polygon.  Keep a defensive, collective-preserving projection for
        # numerical/asset errors, but expose it through the residual metrics.
        if (bool(torch.any(hover_motor < reserve))
                or bool(torch.any(hover_motor > upper))):
            hover_motor = torch.clamp(hover_motor, reserve, upper)
            collective_error = collective[0] - hover_motor.sum()
            free_margin = torch.clamp(upper - hover_motor, min=0.0)
            if float(free_margin.sum()) > 1e-6 and float(collective_error) > 0.0:
                hover_motor = hover_motor + collective_error * free_margin / free_margin.sum()
            elif float(collective_error) < 0.0:
                removable = torch.clamp(hover_motor - reserve, min=0.0)
                if float(removable.sum()) > 1e-6:
                    hover_motor = hover_motor + collective_error * removable / removable.sum()

        dynamic_wrench = torch.cat([
            torch.zeros(1, dtype=torch.float32), torque_com.view(3)])
        dynamic_motor = torch.linalg.solve(allocation, dynamic_wrench)
        infinity = torch.full_like(dynamic_motor, float("inf"))
        positive_scale = torch.where(
            dynamic_motor > 1e-9,
            (upper - hover_motor) / dynamic_motor,
            infinity,
        )
        negative_scale = torch.where(
            dynamic_motor < -1e-9,
            (hover_motor - reserve) / (-dynamic_motor),
            infinity,
        )
        torque_scale = torch.minimum(
            positive_scale.amin(), negative_scale.amin()).clamp(0.0, 1.0)
        motor_force = hover_motor + torque_scale * dynamic_motor
        motor_force = torch.clamp(motor_force, reserve, upper)
        self.previous_motor_force = motor_force.detach().clone()

        residual = allocation @ motor_force - desired
        residual_scale = torch.tensor(
            [8.0, 32.0, 32.0, 1.0], dtype=torch.float32)
        weighted_error = float(torch.linalg.norm(residual_scale * residual))
        if self.allocation_debug_count < 1:
            print(
                "[COM_ALLOCATOR] com_body=%s desired=%s motor=%s residual=%s"
                % tuple(np.round(value.detach().cpu().numpy(), 5).tolist()
                        for value in (com_body, desired, motor_force, residual)),
                flush=True,
            )
            self.allocation_debug_count += 1
        self.max_allocation_error = max(self.max_allocation_error, weighted_error)
        self.sum_allocation_error_sq += weighted_error * weighted_error
        self.allocation_sample_count += 1
        self.last_motor_scale = float(torque_scale)
        self.last_motor_min = float(motor_force.amin())
        self.last_motor_max = float(motor_force.amax())
        motor_margin = torch.minimum(motor_force - 0.01, 20.0 - motor_force).amin()
        self.min_motor_margin = min(self.min_motor_margin, float(motor_margin))
        if self.last_motor_min <= 0.011:
            self.motor_saturation_frames += 1
        if self.last_motor_min <= reserve + 0.001:
            self.motor_reserve_frames += 1

        # The simulator applies the resultant at the root, so convert the
        # chosen motor forces back to a root-referenced wrench.
        return motor_force.view(1, 4), (self.A @ motor_force).view(1, 4)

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
        integral_limit = 0.30 if self.uses_dcc else 0.6
        integral_leak = 1.0
        self.integral["x"] = float(np.clip(
            integral_leak * self.integral["x"]
            + (self.reference["x"] - float(position[0, 0])) * DT,
            -integral_limit, integral_limit))
        self.integral["y"] = float(np.clip(
            integral_leak * self.integral["y"]
            + (self.reference["y"] - float(position[0, 1])) * DT,
            -integral_limit, integral_limit))
        vx = (self.kp_x * (self.reference["x"] - position[:, 0])
              + 0.4 * self.integral["x"]).clamp(-0.4, 0.4)
        vy = (self.kp_y * (self.reference["y"] - position[:, 1])
              + 0.4 * self.integral["y"]).clamp(-0.4, 0.4)
        dcc_force_world, dcc_torque_world = self.update_dcc()
        angle_limit = 0.25
        if self.uses_dcc:
            error_x = self.reference["x"] - position[:, 0]
            error_y = self.reference["y"] - position[:, 1]
            position_damping = 5.5 if self.uses_com_allocator else 4.5
            # Preserve the baseline position stiffness (2.5 * kp) while
            # independently raising velocity damping.  Scaling the complete
            # outer loop reduced restoring authority and was rejected by A/B.
            theta_feedback = (2.5 * self.kp_x * error_x
                              + self.integral["x"]
                              - position_damping * velocity[:, 0])
            phi_feedback = -(2.5 * self.kp_y * error_y
                             + self.integral["y"]
                             - position_damping * velocity[:, 1])
        else:
            phi_feedback = -2.5 * (vy - velocity[:, 1])
            theta_feedback = 2.5 * (vx - velocity[:, 0])
        # For small angles, body-z thrust produces Fx=T*theta and Fy=-T*phi.
        hover_force = max(self.mass_total * 9.81, 1.0)
        phi = (phi_feedback - dcc_force_world[1] / hover_force).clamp(
            -angle_limit, angle_limit)
        theta = (theta_feedback + dcc_force_world[0] / hover_force).clamp(
            -angle_limit, angle_limit)
        collective = (self.mass_total * 9.81 + 7.0 * (z_desired - velocity[:, 2])
                      + 2.0 * self.integral["z"] + dcc_force_world[2]).clamp(
                          self.collective_min, 30.0)
        angular_body = w2b(quaternion, angular)
        desired_q = e2q(phi, theta, 0.0 * euler[:, 2])
        error_q = qmul(torch.cat([-quaternion[:, :3], quaternion[:, 3:]], 1), desired_q)
        attitude_kp = 20.0
        attitude_kd = 3.5
        attitude_torque = torch.stack([
            attitude_kp * error_q[:, 0] - attitude_kd * angular_body[:, 0],
            attitude_kp * error_q[:, 1] - attitude_kd * angular_body[:, 1],
            12.0 * error_q[:, 2] - 2.5 * angular_body[:, 2]], 1)
        masses, body_com = robot.data.body_mass.torch[0], robot.data.body_com_pos_w.torch[0]
        com_world = (body_com * masses.unsqueeze(1)).sum(0) / masses.sum()
        arm_body = (rot(quaternion).transpose(1, 2)
                    @ (com_world - position[0]).view(1, 3, 1)).squeeze(-1)
        force_body = torch.stack([torch.zeros_like(collective), torch.zeros_like(collective), collective], 1)
        dcc_torque_body = (rot(quaternion).transpose(1, 2)
                           @ dcc_torque_world.view(1, 3, 1)).squeeze(-1)
        if self.uses_com_allocator:
            motor_force, wrench = self.allocate_com_constrained(
                collective, attitude_torque + dcc_torque_body, arm_body[0])
        else:
            torque = (attitude_torque
                      + torch.linalg.cross(arm_body, force_body, dim=-1)
                      + dcc_torque_body)
            delta = (self.A_pinv @ torque.T).T
            delta = delta - delta.mean(dim=1, keepdim=True)
            base = collective.unsqueeze(1) / 4.0
            infinity = torch.full_like(delta, float("inf"))
            positive = torch.where(delta > 1e-9, (20.0 - base) / delta, infinity)
            negative = torch.where(delta < -1e-9, (base - 0.01) / (-delta), infinity)
            scale = torch.minimum(positive.amin(dim=1), negative.amin(dim=1)).clamp(0.0, 1.0).unsqueeze(1)
            motor_force = base + scale * delta
            self.last_motor_scale = float(scale[0, 0])
            self.last_motor_min = float(motor_force.amin())
            self.last_motor_max = float(motor_force.amax())
            motor_margin = torch.minimum(motor_force - 0.01, 20.0 - motor_force).amin()
            self.min_motor_margin = min(self.min_motor_margin, float(motor_margin))
            if float(scale[0, 0]) < 0.999:
                self.motor_saturation_frames += 1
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
                root_error = float(np.linalg.norm(root - reference))
                self.max_root_error = max(self.max_root_error, root_error)
                self.sum_root_error_sq += root_error * root_error
                self.hover_sample_count += 1
                attitude = q2e(self.robot.data.root_quat_w.torch)[0, :2]
                self.max_attitude_error = max(
                    self.max_attitude_error, float(torch.linalg.norm(attitude)))
                velocity = self.robot.data.root_lin_vel_w.torch[0].cpu().numpy()
                dcc_force = self.dcc_force_world.cpu().numpy()
                dcc_torque = self.dcc_torque_world.cpu().numpy()
                self.telemetry_rows.append([
                    self.hover_sample_count, self.current_phase,
                    *(1000.0 * (root - reference)),
                    *(1000.0 * velocity),
                    *np.degrees(attitude.cpu().numpy()),
                    *dcc_force, *dcc_torque,
                    self.last_motor_scale, self.last_motor_min, self.last_motor_max,
                    (math.sqrt(self.sum_allocation_error_sq /
                               max(self.allocation_sample_count, 1))),
                ])

    def save_telemetry(self):
        if not self.telemetry_rows:
            return
        path = os.path.join(
            PROJECT_DIR, "grasp_workbench_%s_telemetry.csv" % self.control_mode)
        header = [
            "sample", "phase", "error_x_mm", "error_y_mm", "error_z_mm",
            "velocity_x_mm_s", "velocity_y_mm_s", "velocity_z_mm_s",
            "roll_deg", "pitch_deg", "dcc_fx_n", "dcc_fy_n", "dcc_fz_n",
            "dcc_tx_nm", "dcc_ty_nm", "dcc_tz_nm", "motor_scale",
            "motor_min_n", "motor_max_n", "allocation_weighted_rms",
        ]
        with open(path, "w", newline="", encoding="utf-8") as stream:
            writer = csv.writer(stream)
            writer.writerow(header)
            writer.writerows(self.telemetry_rows)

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
        open(self.log_path, "w", encoding="utf-8").close()
        self.timeline.pause()
        try:
            self.status("Controller mode: %s" % self.mode_label)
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
            if self.uses_dcc:
                self.status("DCC v1: applying 700-frame jerk-limited hover transition")
                await self.transition_reference(fixed_root, 700, GRIP_OPEN)
                self.integral["x"] = 0.0
                self.integral["y"] = 0.0
                await self.settle_hover(GRIP_OPEN)
                if self.uses_com_allocator:
                    # The common hover gate may time out on velocity while the
                    # position transient is still decaying.  Start allocator
                    # metrics from the same settled manipulation condition,
                    # not from the last few frames of the approach transition.
                    await self.frames(120, GRIP_OPEN)
            else:
                self.reference["x"], self.reference["y"], self.reference["z"] = [
                    float(v) for v in fixed_root]
                await self.frames(700, GRIP_OPEN)
                await self.frames(120, GRIP_OPEN)
            self.reset_dcc_state()
            self.reset_hover_metrics()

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
            closure_joints = ([4.5, 0.0, 0.0, 0.0, -4.5]
                              if self.uses_com_allocator
                              else [0.0, 0.0, 0.0, 0.0, 0.0])
            await self.move_arm_joints(
                closure_joints, 1400, GRIP_OPEN,
                stop_gap=(0.045 if self.uses_com_allocator else 0.040))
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
            rms_root_error = math.sqrt(
                self.sum_root_error_sq / max(self.hover_sample_count, 1))
            allocation_rms = math.sqrt(
                self.sum_allocation_error_sq / max(self.allocation_sample_count, 1))
            target_20mm = self.max_root_error < 0.020
            success = (center_distance < 0.055 and lift > 0.08
                       and self.max_root_error < 0.08 and root_error < 0.05)
            self.result = dict(success=success, baseline="visual_attachment",
                               control_mode=self.control_mode,
                               target_20mm=target_20mm,
                               entry_gap=entry_gap, center_distance=center_distance,
                               lift=lift, carry=carry, root_error=root_error,
                               max_root_error=self.max_root_error,
                               rms_root_error=rms_root_error,
                               max_attitude_error=self.max_attitude_error,
                               max_dcc_force=self.max_dcc_force,
                               max_dcc_torque=self.max_dcc_torque,
                               min_motor_margin=self.min_motor_margin,
                               motor_saturation_frames=self.motor_saturation_frames,
                               motor_reserve_frames=self.motor_reserve_frames,
                               allocation_rms=allocation_rms,
                               max_allocation_error=self.max_allocation_error,
                               gripper_joint=float(self.robot.data.joint_pos.torch[0, 5]))
            verdict = "LIFT VALIDATION PASSED" if success else "LIFT VALIDATION FAILED"
            self.status("%s (visual attachment): entry %.1f mm, lift %.3f m, drift-x %.3f m, UAV error %.1f/%.1f mm; view paused"
                        % (verdict, 1000.0 * entry_gap, lift, carry,
                           1000.0 * root_error, 1000.0 * self.max_root_error))
            self.status(
                "Controller metrics (%s): RMS %.1f mm, attitude peak %.2f deg, "
                "DCC wrench %.2f N / %.3f Nm, motor margin %.2f N, hard-limit %d, "
                "reserve-active %d frames, allocation RMS %.3f, "
                "20 mm target=%s"
                % (self.mode_label, 1000.0 * rms_root_error,
                   math.degrees(self.max_attitude_error), self.max_dcc_force,
                   self.max_dcc_torque, self.min_motor_margin,
                   self.motor_saturation_frames, self.motor_reserve_frames,
                   allocation_rms, "PASS" if target_20mm else "MISS")
            )
            return self.result
        except asyncio.CancelledError:
            self.status("Run stopped; current view preserved")
            return None
        except Exception:
            self.status("Run failed; see %s for details" % os.path.basename(self.log_path))
            with open(self.log_path, "a", encoding="utf-8") as stream:
                stream.write(traceback.format_exc() + "\n")
            return None
        finally:
            self.save_telemetry()
            self.running = False
            self.timeline.pause()
