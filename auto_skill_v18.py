# -*- coding: utf-8 -*-
"""auto_skill_v1.py -- 任务层五阶段自主技能状态机（S0..S5）。

单 SimulationApp 进程内连续执行；试验间写 root pose / 关节目标 / payload 位姿复位，
不重启 app。判据只用状态量（位置/姿态/关节角/夹爪开度/接触力），无像素判据；
yaw 硬锁 0；不训网络。canonical 两件 teleop_m1.py / w7_2p4c_tasks.py 一字不改：
其 FlightController 类与 math helpers 由源码逐字切片 exec 进 stub ARGS 命名空间。

CLI:
  python auto_skill_v1.py --headless --smoke
  python auto_skill_v1.py --headless --trials 12 --out results/auto_skill_v1
  python auto_skill_v1.py --headless --baseline-teleop
"""
from __future__ import annotations

import argparse
import json
import math
import os
import pathlib
import sys
import time
import types

for _v in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "NUMEXPR_NUM_THREADS"):
    os.environ[_v] = "4"

PROJECT = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(PROJECT))

import numpy as np  # noqa: E402
import torch  # noqa: E402

torch.set_num_threads(4)
os.environ.setdefault("OMNI_KIT_ACCEPT_EULA", "YES")

EXPERIENCE = (r"D:\Software\Miniconda3\envs\vla\Lib\site-packages\isaacsim\apps"
              r"\isaacsim.exp.full.kit")

# ---------------- frozen constants (teleop L323-330) ----------------
DT = 1.0 / 60.0
HOVER_Z = 1.30
MASS_EXPECTED = 1.872
GRAVITY = 9.81
KP_P, KI_P, KP_V, VCLAMP = 0.6, 0.3, 2.0, 0.4
KPA, KDA, KPY = 10.0, 3.5, 1.2
MAX_TILT = 0.20
YAW_RATE_MAX, YAW_ACC_MAX, YAW_NET_WARN = 30.0, 120.0, 2.0
JOINT_NAMES = ("shoulder_pan", "shoulder_lift", "elbow_flex",
               "wrist_flex", "wrist_roll", "gripper")
ARM_SLEW = 0.02          # rad/frame
GRIP_SLEW = 0.02         # g/frame
MAX_HV = 0.30            # m/s 水平（遥操作层同款）
MAX_VV = 0.25            # m/s 垂直
SEED = 5121

PAYLOAD_INIT = np.array([0.0, 2.0, 1.0165])
# 柱顶静置接触面中心 z：柱顶 1.000 + 半物宽 0.015 = 1.015（与 POST2[2] / gate_s5 一致）。
# authored 生成位姿 1.0165 离柱顶 1.5mm 防穿模；重力下沉到 1.0150 属预期静置，不是脱柱。
POSTTOP_REST_Z = 1.015
PAYLOAD_MASS = 0.02
PAYLOAD_SIZE = 0.03
FRICTION = 0.80
POST2 = np.array([0.6, 2.0, 1.015])
# GRIP_CENTER 深度（teleop_m1.py L134 --grip-center-depth 默认 .08；grasp_1p7 L110/L141）。
GRIP_DEPTH = 0.08
# 改动 3：Run-5 实测闭合平面比物块中心低 2.614 mm；S2/S3 垂直目标整体抬高补偿。
PLANE_Z_CORR = 0.002614
# 改动 1：两段式进场分段限速（m/s）。远段 0.30（遥操作上限）；近段(<60mm) 0.05；贴附(<10mm) 0.005。
S2_V_FAR, S2_V_NEAR, S2_V_TOUCH = 0.30, 0.05, 0.005
S2_NEAR_M, S2_TOUCH_M = 0.06, 0.01
# ---- v18 接触门（contact-event gating）常量块；GATE_SOURCE="distance" 可切回 v16 距离门对照 ----
GATE_SOURCE = "contact"     # "contact" | "distance"
FN_CONTACT = 0.01            # N，事件阈值（只判"0→非0"事件，不承担标定力值意义）
FN_STREAK = 3                # 连续帧接触计数门槛
T_CONTACT_TIMEOUT = 3.0      # s，从 insert 子步进入起算；超时未检出接触记 E_NO_CONTACT 并回退原距离门退场
HOVER_REF = np.array([0.0, 0.0, HOVER_Z])
# S1 stand-off：目标物 −0.20 m·进场方向(+X)；z_high=max(start_z,pre_z)+0.15=1.45（PREREG §4 S1）
S1_PRE = np.array([-0.20, 2.0, 1.45])
CRUISE_REF = S1_PRE
# S2 体悬停高度保持走廊 ~1.30；工具点对位由臂完成（PREREG §4 S2 无机体 z 门）
GRASP_TARGET = np.array([0.0, 2.0, 1.300])
# 主臂 home 角（PREREG §2.3，leader_home）；预抓取 q_pre=leader_home，q_pre[4]=π/2
LEADER_HOME5 = np.array([0.0002, 0.0322, -0.0363, 0.1318, 0.0049])

# 阶段超时（s），冻结表
TIMEOUT = {"S0": 15.0, "S1": 12.0, "S2": 20.0, "S3": 4.0, "S4": 6.0, "S5": 40.0}
MAX_RETRY = 3

# 不安全事件阈值
UNSAFE_TILT_DEG = 15.0
UNSAFE_XY = 2.2
UNSAFE_Z = (0.5, 2.0)
UNSAFE_FORCE_N = 4.0
UNSAFE_SLIP_M = 0.05


def parse_args():
    p = argparse.ArgumentParser()
    p.add_argument("--headless", action="store_true")
    p.add_argument("--trials", type=int, default=12)
    p.add_argument("--out", default=str(PROJECT / "results" / "auto_skill_v18"))
    p.add_argument("--smoke", action="store_true")
    p.add_argument("--baseline-teleop", action="store_true")
    p.add_argument("--calibrate-only", action="store_true",
                   help="只跑 C1/C2 标定并落 calibration_v18.json，随后退出")
    p.add_argument("--seed", type=int, default=SEED)
    p.add_argument("--tag", default="v18block", help="产物后缀（v18block 不覆盖 v1–v16 任何产物）")
    p.add_argument("--metrology-probe", action="store_true",
                   help="只做运行时单指 metrology 真值对拍，落探针 JSON 后退出")
    p.add_argument("--h1-probe", action="store_true",
                   help="H1 静态探针：wrist_roll 0/π/2 两档量 grip_world−物块中心三轴，落 JSON 后退出")
    p.add_argument("--d1-probe", action="store_true",
                   help="D1 对照探针：快照法 offset vs 实测法 mid_surface，两档三轴残差，落 JSON 后退出")
    p.add_argument("--d2-reset-probe", action="store_true",
                   help="D2 复位探针：复位→写回柱顶→捕获 initial_object→断言，打印三坐标后退出")
    p.add_argument("--y-step-probe", action="store_true",
                   help="y 阶跃最小实验：静态给 flight.ref y ±19mm 各一档，量跟随/稳态误差/收敛时间")
    p.add_argument("--inject-slip", action="store_true",
                   help="D3 故障注入：首次 S2 人为置 E_SLIP 并把物块写到地面 spawn，验证重试前复位")
    p.add_argument("--along-step-probe", action="store_true",
                   help="沿向只测形态：静态 0.005m/s 位置阶跃后撤销速度，量过冲/稳定时间，记两条沿向误差序列")
    p.add_argument("--along-scan-probe", action="store_true",
                   help="v7 幅度扫描：4 档 5/10/20/40mm 沿向阶跃，锚到物块后 100mm，量 v0/幅度、稳态残余、长 hold 衰减")
    return p.parse_args()


ARGS_CLI = parse_args()
OUT = pathlib.Path(ARGS_CLI.out)
TAG = ARGS_CLI.tag
(OUT / f"logs_{TAG}").mkdir(parents=True, exist_ok=True)


def log_line(msg: str) -> None:
    print(msg, flush=True)


def _json_default(o):
    if hasattr(o, "tolist"):
        return o.tolist()
    if isinstance(o, (np.floating, np.integer)):
        return float(o)
    return str(o)


def jdump(obj, indent=None) -> str:
    return json.dumps(obj, ensure_ascii=False, indent=indent, default=_json_default)


# ============================ app / scene ============================
from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": ARGS_CLI.headless, "width": 640, "height": 480,
                      "renderer": "RayTracedLighting", "anti_aliasing": 0},
                     experience=EXPERIENCE)

import isaaclab.sim as sim_utils  # noqa: E402
from isaaclab.actuators import ImplicitActuatorCfg  # noqa: E402
from isaaclab.assets import ArticulationCfg, AssetBaseCfg, RigidObjectCfg  # noqa: E402
from isaaclab.scene import InteractiveScene, InteractiveSceneCfg  # noqa: E402
from isaaclab.sensors import ContactSensorCfg  # noqa: E402
from isaaclab.sim import SimulationCfg, SimulationContext  # noqa: E402
from isaaclab.sim.utils.stage import use_stage  # noqa: E402
from isaaclab.utils import configclass  # noqa: E402
import isaaclab_physx.assets.articulation.articulation as articulation_module  # noqa: E402

articulation_module.Articulation._log_articulation_info = lambda self: None  # noqa: E731

ASSET = PROJECT / "assets" / "mounted_arl_so101_down_axis_x_candidate.usda"

# ---- stub module-level ARGS that canonical FlightController reads ----
STUB = types.SimpleNamespace(
    thrust_model="baseline010", hover_controller="v3", tool_tracking="legacy",
    rate_filter_hz=2.0, yaw_follow=False, yaw_kp=2.5,
    com_ff_mode="manual", mpc_arm="baseline")

# ---- slice canonical helpers + FlightController verbatim (canonical not edited) ----
_src = (PROJECT / "teleop_m1.py").read_text(encoding="utf-8")


def _slice(s, start, end):
    i = s.index(start)
    j = s.index(end, i)
    return s[i:j]


_helpers = _slice(_src, "def q2e(", "class FlightController:")
_class = _slice(_src, "class FlightController:", "class M1Metrics:")
_ns = dict(np=np, torch=torch, ARGS=STUB, DT=DT, GRAVITY=GRAVITY, HOVER_Z=HOVER_Z,
           KP_P=KP_P, KI_P=KI_P, KP_V=KP_V, VCLAMP=VCLAMP, KPA=KPA, KDA=KDA,
           KPY=KPY, MAX_TILT=MAX_TILT, YAW_RATE_MAX=YAW_RATE_MAX,
           YAW_ACC_MAX=YAW_ACC_MAX, YAW_NET_WARN=YAW_NET_WARN, math=math,
           log=log_line)
exec(compile(_helpers, "teleop_m1.py:helpers", "exec"), _ns)
exec(compile(_class, "teleop_m1.py:FlightController", "exec"), _ns)
FlightController = _ns["FlightController"]
q2e = _ns["q2e"]

from teleop_gripper import GripperChannel  # noqa: E402
from gripper_metrology import FingerMetrology, rotation  # noqa: E402
from grip_compliance import GripCompliance  # noqa: E402
from grip_slip_compensation import SlipCompensator  # noqa: E402


@configclass
class SceneCfg(InteractiveSceneCfg):
    follower = ArticulationCfg(
        prim_path="{ENV_REGEX_NS}/Follower",
        spawn=sim_utils.UsdFileCfg(usd_path=str(ASSET), activate_contact_sensors=True),
        init_state=ArticulationCfg.InitialStateCfg(pos=(0.0, 0.0, HOVER_Z)),
        actuators={
            "arm": ImplicitActuatorCfg(joint_names_expr=list(JOINT_NAMES[:5]),
                                        stiffness=400.0, damping=80.0,
                                        effort_limit=10.0, velocity_limit=10.0),
            "gripper": ImplicitActuatorCfg(joint_names_expr=("gripper",),
                                           stiffness=2.0, damping=0.08,
                                           effort_limit=0.18, velocity_limit=0.3)})
    payload = RigidObjectCfg(
        prim_path="{ENV_REGEX_NS}/Payload",
        spawn=sim_utils.CuboidCfg(size=(PAYLOAD_SIZE,) * 3,
                                  activate_contact_sensors=True,
                                  rigid_props=sim_utils.UsdPhysicsRigidBodyCfg(),
                                  collision_props=sim_utils.UsdPhysicsCollisionCfg(),
                                  mass_props=sim_utils.MassCfg(mass=PAYLOAD_MASS),
                                  physics_material=sim_utils.RigidBodyMaterialCfg(
                                      static_friction=FRICTION, dynamic_friction=FRICTION),
                                  visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(.95, .08, .04))),
        init_state=RigidObjectCfg.InitialStateCfg(pos=tuple(PAYLOAD_INIT)))
    post = AssetBaseCfg(prim_path="/World/GraspPost",
                         spawn=sim_utils.CuboidCfg(size=(.02, .02, 1.),
                                                   rigid_props=sim_utils.UsdPhysicsRigidBodyCfg(kinematic_enabled=True),
                                                   collision_props=sim_utils.UsdPhysicsCollisionCfg()),
                         init_state=AssetBaseCfg.InitialStateCfg(pos=(0., 2., .5)))
    post2 = AssetBaseCfg(prim_path="/World/Post2",
                         spawn=sim_utils.CuboidCfg(size=(.02, .02, 1.),
                                                   rigid_props=sim_utils.UsdPhysicsRigidBodyCfg(kinematic_enabled=True),
                                                   collision_props=sim_utils.UsdPhysicsCollisionCfg()),
                         init_state=AssetBaseCfg.InitialStateCfg(pos=(.6, 2., .5)))
    ground = AssetBaseCfg(prim_path="/World/Ground", collision_group=-1,
                          spawn=sim_utils.GroundPlaneCfg())
    dome = AssetBaseCfg(prim_path="/World/Dome",
                        spawn=sim_utils.DomeLightCfg(intensity=2500.0))
    sun = AssetBaseCfg(prim_path="/World/Sun",
                       spawn=sim_utils.DistantLightCfg(intensity=1800.0, angle=1.0))
    grasp_fixed = ContactSensorCfg(
        prim_path="{ENV_REGEX_NS}/Follower/base_link/MountedArm/SO101/gripper",
        filter_prim_paths_expr=["{ENV_REGEX_NS}/Payload"],
        track_friction_forces=True)
    grasp_moving = ContactSensorCfg(
        prim_path="{ENV_REGEX_NS}/Follower/base_link/MountedArm/SO101/moving_jaw_so101_v1",
        filter_prim_paths_expr=["{ENV_REGEX_NS}/Payload"],
        track_friction_forces=True)


sim = SimulationContext(SimulationCfg(device="cpu", use_newton_actuators=False,
                                      dt=DT, visualizer_cfgs=[]))
with use_stage(sim.stage):
    scene = InteractiveScene(SceneCfg(num_envs=1, env_spacing=6.0))
    # 对齐 teleop_m1.py L786-789：两指 body 上显式挂 PhysxContactReportAPI，阈值 0.
    # 缺这一步 ContactSensor 读不到法向力（produces 全 0）。
    from pxr import PhysxSchema  # noqa: E402
    for name in ('gripper', 'moving_jaw_so101_v1'):
        prim = sim.stage.GetPrimAtPath(
            '/World/envs/env_0/Follower/base_link/MountedArm/SO101/' + name)
        if prim and prim.IsValid():
            PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr(0.)
        else:
            log_line(f"[warn] report-API prim invalid: {name}")
sim.reset()
scene.reset()

robot = scene["follower"]
payload = scene["payload"]
sensor_f = scene["grasp_fixed"]
sensor_m = scene["grasp_moving"]
ids = [robot.joint_names.index(n) for n in JOINT_NAMES]
HOME = robot.data.joint_pos.torch[0, ids].cpu().numpy().copy()
SOFT = robot.data.soft_joint_pos_limits.torch[0, ids].cpu().numpy()
GRIP_LIM = robot.data.joint_limits.torch[0, ids[5]].cpu().numpy().copy()
channel = GripperChannel(GRIP_LIM, calibrated=True)
flight = FlightController(robot)

# 预抓取位形：leader_home，第 5 维（wrist_roll）= π/2（PREREG §2.3 / grasp_1p7 L72-73）
Q_PRE = LEADER_HOME5.copy()
Q_PRE[4] = math.pi / 2.0

# Run-4 标定结果（C1 锚点偏置 / C2 位置环稳态偏置），由 calibrate() 填充并前馈补偿。
CALIB = {
    "c1": None,          # 锚点常值偏置 b_along/b_cross/b_depth（mean/std，m）
    "c2": None,          # 位置环稳态偏置 b_pos（世界系 xyz，m），5 setpoint 明细
    "b_pos": np.zeros(3),    # 前馈：ref_cmd = desired - b_pos
    "b_anchor": np.zeros(3),  # 前馈：目标工具点 += b_anchor（世界系）
    "c2_choice": None,  # "feedforward" / "align_params"
    "notes": [],
}


def ff(desired):
    """位置环常值偏置前馈：命令 ref = 期望位姿 − 实测稳态偏置 b_pos。"""
    return np.asarray(desired, dtype=np.float64) - CALIB["b_pos"]

BODY_NAMES = list(robot.body_names)
try:
    FIXED_BODY = BODY_NAMES.index("gripper")
    MOVING_BODY = BODY_NAMES.index("moving_jaw_so101_v1")
except ValueError:
    FIXED_BODY, MOVING_BODY = None, None

# 静态 metrology 几何只构造一次（mesh 顶点不变），每帧用物理位姿重算内表面交点。
try:
    METRO = FingerMetrology(sim.stage, "/World/envs/env_0/Follower")
except Exception as _e:  # noqa: BLE001
    METRO = None
    log_line(f"[warn] FingerMetrology init failed: {_e!r}")

# 柔顺夹爪闸（teleop L706-708 / L810-811：stiffness 2.0 / damping .08 / effort .18 /
# max_deflection .09）+ 滑移补偿（SlipCompensator，力帽 2.5 N）。
guard = GripCompliance(GRIP_LIM, DT, target_force=1.0, max_deflection=0.09)
slip_guard = SlipCompensator(DT)

_GRASP_DEST = {"v": None}


def inner_surfaces():
    """复刻 grasp_1p7 L22-33：两指内表面在 z=-0.08 截线的 x 极值。返回 (fmax, mmin) 或 None。"""
    if METRO is None or FIXED_BODY is None:
        return None
    p = robot.data.body_pos_w.torch[0, [FIXED_BODY, MOVING_BODY]].cpu().numpy()
    q = robot.data.body_quat_w.torch[0, [FIXED_BODY, MOVING_BODY]].cpu().numpy()
    rf, rj = rotation(q[0]), rotation(q[1])
    moving = (METRO.geometry["moving_jaw_so101_v1"] @ rj.T + p[1] - p[0]) @ rf
    f = METRO.intersections(METRO.geometry["gripper"], GRIP_DEPTH)
    m = METRO.intersections(moving, GRIP_DEPTH)
    if not len(f) or not len(m):
        return None
    return float(f.max()), float(m.min())


def _intersect_3d(tris, depth, x_line=0.0):
    """复刻 FingerMetrology.intersections 解算，返回交点 3D 点（body 系），供表面中点实测。"""
    a = tris[:, 0, :]
    u = tris[:, 1, :] - a
    v = tris[:, 2, :] - a
    det = u[:, 1] * v[:, 2] - u[:, 2] * v[:, 1]
    good = np.abs(det) > 1e-12
    a, u, v, det = a[good], u[good], v[good], det[good]
    dx, dz = x_line - a[:, 1], -depth - a[:, 2]
    b = (dx * v[:, 2] - dz * v[:, 1]) / det
    c = (u[:, 1] * dz - u[:, 2] * dx) / det
    good = (b >= -1e-7) & (c >= -1e-7) & (b + c <= 1 + 1e-7)
    return a[good] + b[good, None] * u[good] + c[good, None] * v[good]


def surface_midpoint_world():
    """两指内表面实测中点：固定/动指各取闭合平面交点质心，固定体系内求中点再变换到世界系。
    返回 mid_local/mid_world/f_local/m_local；METRO 不可用时返回 None。"""
    if METRO is None or FIXED_BODY is None:
        return None
    p = robot.data.body_pos_w.torch[0, [FIXED_BODY, MOVING_BODY]].cpu().numpy()
    q = robot.data.body_quat_w.torch[0, [FIXED_BODY, MOVING_BODY]].cpu().numpy()
    rf, rj = rotation(q[0]), rotation(q[1])
    moving = (METRO.geometry["moving_jaw_so101_v1"] @ rj.T + p[1] - p[0]) @ rf
    f = _intersect_3d(METRO.geometry["gripper"], GRIP_DEPTH)
    m = _intersect_3d(moving, GRIP_DEPTH)
    if not len(f) or not len(m):
        return None
    F = f.mean(0)
    M = m.mean(0)
    mid_local = (F + M) / 2.0
    return dict(mid_local=mid_local, mid_world=p[0] + rf @ mid_local,
                f_local=F, m_local=M)


def tool_pose():
    """逐帧重算工具位姿与机体偏移。

    - anchor_local/tool_world：进场锚点（复刻 grasp_1p7 L139-147，固定指内表面 + 半物宽 + 间隙）。
    - grip_local/grip_world：GRIP_CENTER 闭合平面中心（复刻 grasp_1p7 L108-113，两指内表面
      中点 X，深度 −GRIP_DEPTH）；S2 对位/S4 横向闭环以它为准。
    返回 dict: pf, rf, local, tool_world, grip_local, grip_world, surfaces, obj_rel_x。
    """
    obj = payload_pos()
    pf = robot.data.body_pos_w.torch[0, FIXED_BODY].cpu().numpy()
    rf = rotation(robot.data.body_quat_w.torch[0, FIXED_BODY].cpu().numpy())
    root = robot.data.root_pos_w.torch[0].cpu().numpy()
    surfaces = inner_surfaces()
    if surfaces is None:
        dest = grasp_destination()
        return dict(pf=pf, rf=rf, local=None, tool_world=dest,
                    grip_local=None, grip_world=dest, ref_local=None, ref_world=dest,
                    surfaces=None, obj_rel_x=None, offset=None)
    inner = surfaces[0]
    grip_x = (surfaces[0] + surfaces[1]) / 2.0
    local = np.array([inner + PAYLOAD_SIZE / 2 + .005, 0., -GRIP_DEPTH])
    grip_local = np.array([grip_x, 0., -GRIP_DEPTH])
    tool_world = pf + rf @ local
    grip_world = pf + rf @ grip_local
    # v5 回滚 D1：偏置退回 legacy anchor 工具点 tool_world−root（v3 用法）；
    # ref_world 仅作 grip_world 别名保留给诊断探针，S2 生产链路用 tool_world。
    offset = tool_world - root
    ref_local = grip_local
    ref_world = grip_world
    obj_rel_x = float(((obj - pf) @ rf)[0])
    return dict(pf=pf, rf=rf, local=local, tool_world=tool_world,
                grip_local=grip_local, grip_world=grip_world,
                ref_local=ref_local, ref_world=ref_world, surfaces=surfaces,
                obj_rel_x=obj_rel_x, offset=offset)


def grasp_destination():
    """复刻 grasp_1p7 L139-147：固定指内表面锚点补偿后的机体目的地。

    机体原点 ≠ 抓取锚点；直接对物会让两指偏在物侧 20cm+。计算失败回退 GRASP_TARGET。
    """
    if _GRASP_DEST["v"] is not None:
        return _GRASP_DEST["v"]
    dest = GRASP_TARGET.copy()
    try:
        metro = FingerMetrology(sim.stage, "/World/envs/env_0/Follower")
        hits = metro.intersections(metro.geometry["gripper"], GRIP_DEPTH)
        inner = float(hits.max())
        local = np.array([inner + PAYLOAD_SIZE / 2 + .005, 0., -GRIP_DEPTH])
        pf = robot.data.body_pos_w.torch[0, FIXED_BODY].cpu().numpy()
        rf = rotation(robot.data.body_quat_w.torch[0, FIXED_BODY].cpu().numpy())
        root = robot.data.root_pos_w.torch[0].cpu().numpy()
        obj = payload.data.root_pos_w.torch[0].cpu().numpy()
        dest = obj - (pf + rf @ local - root)
    except Exception:  # noqa: BLE001
        pass
    dest[2] += PLANE_Z_CORR  # 改动 3：闭合平面高度补偿 +2.614mm
    _GRASP_DEST["v"] = dest
    return dest


# --------------------------- state readers ---------------------------
def read_state():
    pos = robot.data.root_pos_w.torch[0].cpu().numpy()
    quat = robot.data.root_quat_w.torch
    eul = q2e(quat)[0].cpu().numpy()
    lin = robot.data.root_lin_vel_w.torch[0].cpu().numpy()
    ang = robot.data.root_ang_vel_w.torch[0].cpu().numpy()
    q = robot.data.joint_pos.torch[0, ids].cpu().numpy()
    return pos, eul, lin, ang, q


def payload_pos():
    return payload.data.root_pos_w.torch[0].cpu().numpy().copy()


def contact_forces():
    def _fn(s):
        m = s.data.normal_force_matrix_w.torch.reshape(-1, 3)
        return float(m.sum(0).norm())
    return _fn(sensor_f), _fn(sensor_m)


def contact_torque():
    """复刻 grasp_1p7 L36-48：逐指 cross(p-finger, F) 求和。"""
    if FIXED_BODY is None:
        return 0.0
    c_world = robot.data.root_pos_w.torch[0].cpu().numpy()
    tau = np.zeros(3)
    for body_id, sensor in ((FIXED_BODY, sensor_f), (MOVING_BODY, sensor_m)):
        if body_id is None:
            continue
        p = robot.data.body_pos_w.torch[0, body_id].cpu().numpy()
        F = sensor.data.normal_force_matrix_w.torch.reshape(-1, 3).sum(0).cpu().numpy()
        tau += np.cross(p - c_world, F)
    return float(np.linalg.norm(tau))


# --------------------------- v18block presence recorder ---------------------------
# 纯逐帧记录：只读取状态写 JSONL，不改任何控制律 / 限速 / 冻结门槛 / 复位逻辑。
# 阈值常量沿用冻结件；F_tip / μW 为可行性测算口径（不参与任何闸口判定）。
F_TIP_H15_N = 0.131
F_TIP_H30_N = 0.065
F_SLIDE_N = 0.157

REC = None

# D3 故障注入（仅探针用，默认关闭）：首次 S2 人为置 E_SLIP，并把物块写到地面
# spawn 位，模拟真实脱柱后的状态，供重试前复位路径逐帧验证。不改阈值/增益/限速。
INJECT_SLIP = {"active": False, "armed": False, "done": False}
INJECT_GROUND_SPAWN = [0.12, 2.0, 0.015]
INJECT_SLIP["active"] = bool(ARGS_CLI.inject_slip)


class PresenceRecorder:
    """一帧一行落 payload_track_v18block.jsonl；record 不回写控制器任何量。"""

    def __init__(self, out_path):
        self.path = pathlib.Path(out_path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.frame = 0
        self._fh = open(self.path, "a", encoding="utf-8")
        self.records = []
        # v18 接触门落盘计数：首触帧号 / 未检出接触帧数（仅统计 contact_flag=False 帧）
        self.first_contact_frame = None
        self.no_contact_count = 0

    def record(self, phase, substep):
        try:
            pos, eul, lin, ang, q = read_state()
            obj = payload_pos()
            obj_q_wxyz = payload.data.root_quat_w.torch[0].cpu().numpy()
            obj_q_xyzw = np.array([obj_q_wxyz[1], obj_q_wxyz[2], obj_q_wxyz[3],
                                   obj_q_wxyz[0]])
            fn_f, fn_m = contact_forces()
            # v18 接触门逐帧事件标记：max(fn_f, fn_m) > FN_CONTACT；阈值只判 0→非0 事件。
            contact_flag = bool(max(fn_f, fn_m) > FN_CONTACT)
            if contact_flag and self.first_contact_frame is None:
                self.first_contact_frame = self.frame
            if not contact_flag:
                self.no_contact_count += 1
            tp = tool_pose()
            gap_f = gap_m = None
            grip_world = None
            if tp["surfaces"] is not None and tp["obj_rel_x"] is not None:
                gap_f = tp["obj_rel_x"] - tp["surfaces"][0]
                gap_m = tp["surfaces"][1] - tp["obj_rel_x"]
            if tp["grip_world"] is not None:
                grip_world = tp["grip_world"]
            d_obj = float(np.linalg.norm(obj - PAYLOAD_INIT))
            d_drone = float(np.linalg.norm(obj - pos))
            rec = {
                "frame": self.frame,
                "t_s": round(self.frame * DT, 4),
                "phase": phase,
                "substep": substep,
                "obj_pos_xyz": [round(float(v), 6) for v in obj],
                "obj_quat_xyzw": [round(float(v), 5) for v in obj_q_xyzw],
                "dx_mm": round(float((obj[0] - PAYLOAD_INIT[0]) * 1000), 3),
                "dy_mm": round(float((obj[1] - PAYLOAD_INIT[1]) * 1000), 3),
                "dz_mm": round(float((obj[2] - PAYLOAD_INIT[2]) * 1000), 3),
                "obj_disp_mm": round(d_obj * 1000, 3),
                "drone_pos_xyz": [round(float(v), 6) for v in pos],
                "drone_dx_mm": round(float((pos[0] - obj[0]) * 1000), 3),
                "drone_dy_mm": round(float((pos[1] - obj[1]) * 1000), 3),
                "drone_dz_mm": round(float((pos[2] - obj[2]) * 1000), 3),
                "drone_obj_dist_mm": round(d_drone * 1000, 3),
                "grip_world_xyz": [round(float(v), 6) for v in grip_world]
                if grip_world is not None else None,
                "plane_z_m": round(float(grip_world[2]), 5)
                if grip_world is not None else None,
                "tool_world_xyz": [round(float(v), 6) for v in tp["tool_world"]]
                if tp["tool_world"] is not None else None,
                "q_arm5": [round(float(v), 5) for v in q[:5]],
                "q_gripper": round(float(q[5]), 5),
                "q_pre_dev_arm5": [round(float(v), 5) for v in (q[:5] - Q_PRE[:5])],
                "flight_ref_xyz": [round(float(v), 6) for v in flight.ref],
                "drone_ref_err_xyz": [round(float(v), 6) for v in (flight.ref - pos)],
                "gap_fixed_mm": round(gap_f * 1000, 3) if gap_f is not None else None,
                "gap_moving_mm": round(gap_m * 1000, 3) if gap_m is not None else None,
                "force_fixed_N": round(fn_f, 5),
                "force_moving_N": round(fn_m, 5),
                "gate_source": GATE_SOURCE,
                "contact_flag": contact_flag,
            }
            if self.frame == 600 and not getattr(self, "_prec_dumped", False):
                self._prec_dumped = True
                obj_w = [round(float(v), 6) for v in obj]
                pos_w = [round(float(v), 6) for v in pos]
                grip_w = None if grip_world is None else [round(float(v), 6) for v in grip_world]
                if grip_world is not None:
                    cy_pre = (obj[1] - grip_world[1]) * 1000.0
                    cz_pre = (obj[2] - grip_world[2]) * 1000.0
                    cn_pre = math.hypot(cy_pre, cz_pre)
                    g3 = [round(float(v), 3) for v in grip_world]
                    o3 = [round(float(v), 3) for v in obj]
                    cn_old = math.hypot((o3[1] - g3[1]) * 1000.0, (o3[2] - g3[2]) * 1000.0)
                else:
                    cy_pre = cz_pre = cn_pre = cn_old = None
                prec = dict(
                    frame=self.frame, t=round(self.frame * DT, 4),
                    obj_pos_raw=[round(float(v), 9) for v in obj],
                    obj_pos_written=obj_w,
                    drone_pos_raw=[round(float(v), 9) for v in pos],
                    drone_pos_written=pos_w,
                    grip_world_raw=None if grip_world is None else [round(float(v), 9) for v in grip_world],
                    grip_world_written=grip_w,
                    cross_y_pre_mm=None if cy_pre is None else round(cy_pre, 3),
                    cross_z_pre_mm=None if cz_pre is None else round(cz_pre, 3),
                    cross_norm_pre_mm=None if cn_pre is None else round(cn_pre, 3),
                    old_round3_cross_norm_mm=None if cn_old is None else round(cn_old, 3),
                    note="v16 影子只读：raw 为帧内 float（9 位留痕），written 为 6 位落盘值；cross_*_pre 为量化前真值（0.001mm）；old_round3 为旧 1mm 栅格口径对照。")
                (self.path.parent / "static_precision_v18.json").write_text(jdump(prec, indent=2), encoding="utf-8")
                if grip_world is not None and tp["offset"] is not None:
                    off_tool_z = float(tp["tool_world"][2] - pos[2])
                    off_grip_z = float(grip_world[2] - pos[2])
                    dest_before_z = float(ff(obj + CALIB["b_anchor"] - tp["offset"])[2]) + PLANE_Z_CORR
                    dest_after_z = float(obj[2] - off_grip_z)
                    target_grip_minus_obj_z = (dest_after_z + off_grip_z - obj[2]) * 1000.0
                    dest_minus_obj_y = -(grip_world[1] - pos[1]) * 1000.0
                    chain1 = dict(
                        frame=self.frame, t=round(self.frame * DT, 4), stage="settle",
                        obj_z_mm=round(obj[2] * 1000.0, 3), pos_z_mm=round(pos[2] * 1000.0, 3),
                        grip_z_mm=round(grip_world[2] * 1000.0, 3),
                        tool_z_mm=round(tp["tool_world"][2] * 1000.0, 3),
                        offset_tool_z_mm=round(off_tool_z * 1000.0, 3),
                        offset_grip_z_mm=round(off_grip_z * 1000.0, 3),
                        dest_z_before_m=round(dest_before_z, 6), dest_z_after_m=round(dest_after_z, 6),
                        target_grip_z_minus_obj_z_mm=round(target_grip_minus_obj_z, 3),
                        ref_z_m=round(float(flight.ref[2]), 6),
                        ref_minus_dest_z_mm=round((float(flight.ref[2]) - dest_after_z) * 1000.0, 3),
                        dest_minus_obj_y_mm=round(dest_minus_obj_y, 3),
                        note="v16 影子只读：before=旧 tool 量点链(含 CORR)，after=新 grip 量点链(无 CORR)；target=grip 目标−obj。")
                    (self.path.parent / "static_z_chain_v18.json").write_text(
                        jdump(dict(records=[chain1]), indent=2), encoding="utf-8")
            self.records.append(rec)
            self._fh.write(jdump(rec) + "\n")
            self._fh.flush()
            self.frame += 1
        except Exception as _e:  # noqa: BLE001
            log_line(f"[presence] record failed frame={self.frame}: {_e!r}")

    def close(self):
        try:
            self._fh.close()
        except Exception:  # noqa: BLE001
            pass


def presence_record(phase, substep):
    if REC is not None:
        REC.record(phase, substep)


# E_SLIP 判据原文（逐字摘自本文件 S2/S4；行号以 v3 副本为准，跑前复核）。
E_SLIP_SOURCE = {
    "file": "auto_skill_v18.py",
    "s2_stage_A": (
        "L1055-1059  if obj_disp > 0.002:\n"
        "    return \"slip\", dict(obj_disp=obj_disp, obj_z=float(obj[2]), fn_f=fn_f,\n"
        "                        fn_m=fn_m, fn_min=fn_min, tau_c=tau_c, force_peak=force_peak,\n"
        "                        approach=approach.round(5).tolist(), stable=stable,\n"
        "                        att_deg=math.degrees(max(abs(eul[0]), abs(eul[1])))), None"
        "   （L1106 汇总为 _fail_transition(\"S2\", \"E_SLIP\", ...)）"),
    "s2_stage_B": (
        "L1135-1140  if obj_disp > 0.002:\n"
        "    res = dict(obj_disp=obj_disp, obj_z=float(obj[2]), fn_f=fn_f, fn_m=fn_m,\n"
        "               fn_min=fn_min, tau_c=tau_c, force_peak=force_peak, ...)\n"
        "    return _fail_transition(\"S2\", \"E_SLIP\", dt_wall, res, att=att_gate), \"E_SLIP\""),
    "s4": (
        "L1278-1283  # 接触后物移 >2mm -> E_SLIP\n"
        "    if had_contact and obj_disp > 0.002:\n"
        "        res = dict(obj_disp=obj_disp, obj_z=float(obj[2]), fn_f=fn_f, fn_m=fn_m, ...)\n"
        "        return _fail_transition(\"S4\", \"E_SLIP\", dt_wall, res, att=att_gate), \"E_SLIP\""),
    "measure": "obj_disp = float(np.linalg.norm(obj - initial_object))（S2）/ norm(obj - obj_ref)（S4）；阈值 0.002 m = 2 mm；S4 须 had_contact=True。",
    "judgement": "判据量是物块相对阶段起点的 3D 位移范数（2 mm），并非单独判 z 下落；它直接判‘物块已移动’，但 2 mm 阈值把横向对位扰动与真实滑落混在同一码内。",
}


def _first_threshold_cross(records, thr):
    for j, r in enumerate(records):
        if r["force_fixed_N"] > thr or r["force_moving_N"] > thr:
            which = "fixed" if r["force_fixed_N"] > thr else "moving"
            return dict(frame=r["frame"], t_s=r["t_s"], side=which,
                        force_N=max(r["force_fixed_N"], r["force_moving_N"]),
                        fixed_N=r["force_fixed_N"], moving_N=r["force_moving_N"],
                        record_index=j)
    return None


def analyze_presence(records, trials):
    first_contact_frame = next((r["frame"] for r in records if r.get("contact_flag")), None)
    no_contact_count = sum(1 for r in records if not r.get("contact_flag", False))
    audit = dict(tag="v18block", n_frames=len(records),
                 gate_source=GATE_SOURCE,
                 first_contact_frame=first_contact_frame,
                 no_contact_count=no_contact_count,
                 thresholds=dict(F_tip_h15_N=F_TIP_H15_N, F_tip_h30_N=F_TIP_H30_N,
                                 F_slide_N=F_SLIDE_N, slip_z_mm=-2.0, slip_xy_mm=5.0),
                 e_slip_source=E_SLIP_SOURCE, trials=[])
    for t in trials:
        audit["trials"].append(dict(trial_id=t["trial_id"], success=t["success"],
                                    reached=t["reached"], fail_code=t["fail_code"],
                                    transitions=[dict(phase=x["phase"], fail_code=x["fail_code"],
                                                      duration_s=x["duration_s"],
                                                      residual=x.get("residual"))
                                                 for x in t["transitions"]]))
    if not records:
        audit["status"] = "no headless records (PREREG_V3.md 未就位，本轮只写记录代码)"
        return audit

    # ---- t_slip：冻结口径 Δz < -2 mm 或 |Δxy| > 5 mm，分别报谁先触发 ----
    t_slip = None
    first_z = first_xy = None
    for j, r in enumerate(records):
        cond_z = r["dz_mm"] < -2.0
        cond_xy = abs(r["dx_mm"]) > 5.0 or abs(r["dy_mm"]) > 5.0
        if first_z is None and cond_z:
            first_z = dict(frame=r["frame"], t_s=r["t_s"], phase=r["phase"],
                           substep=r["substep"], record_index=j,
                           dz_mm=r["dz_mm"], dx_mm=r["dx_mm"], dy_mm=r["dy_mm"])
        if first_xy is None and cond_xy:
            first_xy = dict(frame=r["frame"], t_s=r["t_s"], phase=r["phase"],
                            substep=r["substep"], record_index=j,
                            dx_mm=r["dx_mm"], dy_mm=r["dy_mm"], dz_mm=r["dz_mm"])
        if cond_z or cond_xy:
            # 阶段回溯：回落帧可能落在失败回退重入帧（标签为上一阶段），
            # 取其之前最近一条仍在柱上（z>0.5 m）的记录所属阶段作为真实滑落阶段。
            prev_onpost = None
            for k in range(j - 1, -1, -1):
                if records[k]["obj_pos_xyz"][2] > 0.5:
                    prev_onpost = records[k]
                    break
            real_phase = prev_onpost["phase"] if prev_onpost is not None else r["phase"]
            real_sub = prev_onpost["substep"] if prev_onpost is not None else r["substep"]
            triggers = [n for n, c in (("dz<-2mm", cond_z), ("|dxy|>5mm", cond_xy)) if c]
            t_slip = dict(frame=r["frame"], t_s=r["t_s"], phase=r["phase"],
                          substep=r["substep"], record_index=j,
                          phase_at_slip=real_phase, substep_at_slip=real_sub,
                          label_note="回落帧为失败回退重入帧，阶段标签取自接触前最后一条在柱记录"
                          if prev_onpost is not None and prev_onpost["phase"] != r["phase"] else None,
                          trigger=triggers,
                          trigger_z=first_z, trigger_xy=first_xy,
                          dx_mm=r["dx_mm"], dy_mm=r["dy_mm"], dz_mm=r["dz_mm"],
                          obj_pos_xyz=r["obj_pos_xyz"])
            break
    audit["t_slip"] = t_slip

    # ---- 物块 z 落到 0.015 m 帧 ----
    z_floor = None
    for j, r in enumerate(records):
        if r["obj_pos_xyz"][2] <= 0.015:
            z_floor = dict(frame=r["frame"], t_s=r["t_s"], phase=r["phase"],
                           substep=r["substep"], obj_z=r["obj_pos_xyz"][2])
            break
    audit["z_floor_0p015"] = z_floor

    # ---- 滑落前最后 30 帧 ----
    if t_slip is not None:
        i = t_slip["record_index"]
        pre = records[max(0, i - 30):i]
        if pre:
            first, last = pre[0], pre[-1]
            dx_cum = last["dx_mm"] - first["dx_mm"]
            dy_cum = last["dy_mm"] - first["dy_mm"]
            dt = max(1e-6, last["t_s"] - first["t_s"])
            direction = "x+" if dx_cum > 0 else "x-" if dx_cum < 0 else "x0"
            direction += "/y+" if dy_cum > 0 else "/y-" if dy_cum < 0 else "/y0"
            series = [dict(frame=p["frame"], t_s=p["t_s"], phase=p["phase"], substep=p["substep"],
                           dx_mm=p["dx_mm"], dy_mm=p["dy_mm"], dz_mm=p["dz_mm"],
                           gap_fixed_mm=p["gap_fixed_mm"], gap_moving_mm=p["gap_moving_mm"],
                           force_fixed_N=p["force_fixed_N"], force_moving_N=p["force_moving_N"],
                           drone_obj_dist_mm=p["drone_obj_dist_mm"]) for p in pre]
            audit["pre30"] = dict(
                window_frames=[first["frame"], last["frame"]],
                dx_cum_mm=round(dx_cum, 3), dy_cum_mm=round(dy_cum, 3),
                direction=direction,
                rate_x_mm_s=round(dx_cum / dt, 3), rate_y_mm_s=round(dy_cum / dt, 3),
                min_gap_fixed_mm=min((p["gap_fixed_mm"] for p in pre
                                      if p["gap_fixed_mm"] is not None), default=None),
                min_gap_moving_mm=min((p["gap_moving_mm"] for p in pre
                                      if p["gap_moving_mm"] is not None), default=None),
                last_forces_N=dict(fixed=last["force_fixed_N"], moving=last["force_moving_N"]),
                last_drone_obj_dist_mm=last["drone_obj_dist_mm"],
                last_drone_dxyz_mm=[last["drone_dx_mm"], last["drone_dy_mm"], last["drone_dz_mm"]],
                series=series)
    else:
        audit["pre30"] = None

    # ---- 力阈首次越限 vs t_slip 先后 ----
    crosses = {}
    for thr, label in [(F_TIP_H30_N, "F_tip_h30"), (F_TIP_H15_N, "F_tip_h15"),
                       (F_SLIDE_N, "F_slide")]:
        c = _first_threshold_cross(records, thr)
        if c is not None and t_slip is not None:
            c["relation_to_t_slip"] = "force_first" if c["record_index"] < t_slip["record_index"] else "object_first"
        crosses[label] = c
    audit["force_threshold_cross"] = crosses

    # ---- S2 退出帧边界（最后一条 phase=S2 的记录）----
    s2_idx = [j for j, r in enumerate(records) if r["phase"] == "S2"]
    last_s2_index = s2_idx[-1] if s2_idx else None
    audit["s2_exit"] = dict(last_s2_frame=records[last_s2_index]["frame"] if last_s2_index is not None else None,
                            last_s2_t_s=records[last_s2_index]["t_s"] if last_s2_index is not None else None)

    # ---- E_SLIP 实际触发量（来自 transitions residual，不事后改写口径）----
    e_slip_events = []
    for t in trials:
        for x in t["transitions"]:
            if x["fail_code"] == "E_SLIP":
                e_slip_events.append(dict(trial_id=t["trial_id"], phase=x["phase"],
                                          duration_s=x["duration_s"], residual=x.get("residual")))
    audit["e_slip_actual"] = e_slip_events

    # ---- 分支判定（机械判据：t_slip 早于 S2 退出 ⇒ A；否则 B）----
    slip_before_s2_exit = (t_slip is not None and last_s2_index is not None
                           and t_slip["record_index"] <= last_s2_index)
    if t_slip is not None and last_s2_index is not None:
        t_slip["frames_before_s2_exit"] = last_s2_index - t_slip["record_index"]
    if slip_before_s2_exit:
        audit["branch"] = "A"
        tip_cross = crosses.get("F_tip_h15") or crosses.get("F_tip_h30")
        if tip_cross is not None and tip_cross["record_index"] < t_slip["record_index"]:
            audit["attribution"] = ("接触把物块推倒：动指力先越 F_tip，物块后倒；固定指全程 0 N（单侧接触）。"
                                    f"越阈帧距 t_slip {t_slip['record_index'] - tip_cross['record_index']} 帧；"
                                    "越阈时无人机–物块距离见 pre30.last_drone_obj_dist_mm，下洗是否参与需另测，本轮不下气流结论。")
        else:
            audit["attribution"] = "初始/气流问题：物块先倒，力后出现或未越阈。"
    else:
        audit["branch"] = "B"
        audit["attribution"] = ("到 S2 退出无 t_slip（或滑落晚于 S2 退出）；按分支 B 才允许验 H1"
                                "（wrist_roll 0 vs π/2 两档三轴分量差），本轮未做。")

    # ---- 可行性判定（正确几何口径，不参与闸口；仅分支 A 下结论）----
    feasibility = dict(
        geometry_correction="30 mm 立方居中放在 20×20 mm 柱顶时，质心正投影落在接触面中心（半宽 a=10 mm），在支撑多边形内，属临界稳定，非‘必然倒/质心悬空’。",
        tip_tilt_deg=round(math.degrees(math.atan2(10.0, 15.0)), 1),
        W_N=0.1962, F_tip_h15_N=F_TIP_H15_N, F_tip_h30_N=F_TIP_H30_N,
        F_slide_N=F_SLIDE_N, slide_before_tip=False,
        note="μW=0.157 N > F_tip(h15)=0.131 N，故先倾覆、不先滑走，对应‘推开约 21 mm 后翻落’。",
        scale_reference=dict(run2_peak_N=3.421, run2_peak_x_Ftip=round(3.421 / F_TIP_H15_N, 1),
                             run6_moving_N=0.16681, run6_moving_x_Ftip=round(0.16681 / F_TIP_H15_N, 2)))
    if audit["branch"] == "A":
        feasibility["verdict"] = ("不可行（现状任务）：30 mm 立方 + 20×20 mm 柱顶 + 冻结 ≤4.0 N 接触预算下，"
                                  "临界稳定物块最轻单侧接触 0.16681 N ≈1.27×F_tip 已越阈，4.0 N 预算 ≈30× 倾覆阈，"
                                  "原任务设置与此物体+此支撑面不自洽，成功率上限不由算法决定。")
        feasibility["conditional_options"] = ["柱顶加宽 ≥30 mm 或加托板", "降重心/加凹槽挡边给确定落位",
                             "改任务口径：抓取站立物块 → 抓取已落位物块（任务定义变更，非降难度；任务一变人工基线分母 T_h 不再可比，必须重算）"]
    else:
        feasibility["verdict"] = "分支 B：物块到 S2 退出未滑落，本轮只登记阈值估算，不下可行性结论。"
        feasibility["conditional_options"] = []
    audit["feasibility"] = feasibility
    return audit


# --------------------------- arm sink ---------------------------
class ArmSink:
    """复刻 SimFollowerSink：软限位钳制 + 0.02 rad/frame 限速；每帧补重力补偿 effort。"""

    def __init__(self, limits_lo, limits_hi, initial, g_channel):
        self.lo = np.asarray(limits_lo, dtype=np.float64)
        self.hi = np.asarray(limits_hi, dtype=np.float64)
        self.last = np.asarray(initial, dtype=np.float64).copy()
        self.channel = g_channel
        self.clamped = 0
        self.slew = 0

    def command(self, arm5, g):
        requested = self.last.copy()
        requested[:5] = arm5
        requested[5] = self.channel.angle(g)
        return self._commit(requested)

    def command_angle(self, arm5, grip_angle):
        """直接下发保护后的夹爪角（柔顺 GripCompliance  admittance 输出）。"""
        requested = self.last.copy()
        requested[:5] = arm5
        requested[5] = float(np.clip(grip_angle, self.lo[5], self.hi[5]))
        return self._commit(requested)

    def _commit(self, requested):
        bounded = np.clip(requested, self.lo, self.hi)
        if not np.allclose(requested, bounded, atol=1e-10):
            self.clamped += 1
        delta = np.clip(bounded - self.last, -ARM_SLEW, ARM_SLEW)
        if not np.allclose(bounded - self.last, delta, atol=1e-10):
            self.slew += 1
        target = self.last + delta
        self.last = target.copy()
        full = robot.data.joint_pos.torch.clone()
        full[:, ids] = torch.from_numpy(target.astype(np.float32)).unsqueeze(0)
        robot.actuators.target_command.set_position_index(value=full)
        # 重力补偿 effort（teleop L1116-1121）；柔顺夹爪臂补偿置零（teleop L1119-1120）
        gcomp = robot.data.gravity_compensation_forces.torch[:, robot.num_base_dofs:].clone()
        gcomp[:, ids[5]] = 0.0
        robot.actuators.target_command.set_effort_index(value=gcomp)
        return target


sink = ArmSink(SOFT[:, 0], SOFT[:, 1], HOME, channel)


def apply_physics():
    flight.apply()
    robot.write_data_to_sim()
    payload.write_data_to_sim()
    sim.step(render=False)
    scene.update(DT)


def slew_ref(current, target, dt, vh=MAX_HV, vv=MAX_VV):
    """参考点限速：水平 vh m/s、垂直 vv m/s（不超遥操作层 0.30/0.25 上限）。"""
    current = np.asarray(current, dtype=np.float64)
    target = np.asarray(target, dtype=np.float64)
    out = current.copy()
    dh = target[:2] - current[:2]
    vmax_h = vh * dt
    if np.linalg.norm(dh) > vmax_h:
        dh = dh / np.linalg.norm(dh) * vmax_h
    dz = np.clip(target[2] - current[2], -vv * dt, vv * dt)
    out[:2] = current[:2] + dh
    out[2] = current[2] + dz
    return out


def transit(wp, budget_s, arm5=None, g=1.0):
    """内部过境航点：限速推进，到位或预算到即返回（不做阶段判据）。"""
    if arm5 is None:
        arm5 = HOME[:5]
    t0 = time.monotonic()
    ref = flight.ref.copy()
    while time.monotonic() - t0 < budget_s:
        ref = slew_ref(ref, np.asarray(wp, dtype=np.float64), DT)
        flight.ref[:] = ref
        sink.command(arm5, g)
        apply_physics()
        pos = read_state()[0]
        if np.linalg.norm(pos - np.asarray(wp)) < 0.02:
            break


# --------------------------- safety (PREREG §7 / schema §5) ---------------------------
# 两套口径并列：
#   unsafe_15deg（主口径 E_UNSAFE）：loss_of_control 姿态 >15°、|xy|>2.2、z 出 [0.5,2.0]、
#       NaN、vxy>0.40 持久、pos-ref>0.60、|yaw|>5°；穿透力>4.0 持久、物 z 过低；超限位。
#   att_gate_1p2_exceeded（严格质量口径，布尔，不中止）：姿态 >1.2° 持久 ≥10 帧，
#       属阶段对位质量门（§4），不达标记 exit=false 走正常重试，不算不安全事件。
UNSAFE_TILT_DEG = 15.0
QUALITY_TILT_DEG = 1.2


def unsafe_event(pos, eul, lin, q, obj, fn_f, fn_m, ref, ctr, flight):
    """返回 (unsafe_type|None, detail, att_gate_exceeded:bool)。1.2° 不触发 unsafe。"""
    att_gate = False
    # NaN/Inf
    if not bool(np.all(np.isfinite(np.concatenate([pos, eul, lin, q, obj])))):
        return "loss_of_control", "non_finite", att_gate
    tilt = max(abs(eul[0]), abs(eul[1]))
    # 严格质量门：1.2° 持久 ≥10 帧（不中止，仅标记）
    ctr["tilt12"] = ctr["tilt12"] + 1 if tilt > math.radians(QUALITY_TILT_DEG) else 0
    if ctr["tilt12"] >= 10:
        att_gate = True
    # 主口径不安全：15° 持久 ≥10 帧
    ctr["tilt15"] = ctr["tilt15"] + 1 if tilt > math.radians(UNSAFE_TILT_DEG) else 0
    if ctr["tilt15"] >= 10:
        return "loss_of_control", f"tilt={math.degrees(tilt):.2f}deg>15deg", att_gate
    # 水平速度 >0.40 m/s 持续 ≥10 帧
    vxy = float(np.linalg.norm(lin[:2]))
    ctr["v"] = ctr["v"] + 1 if vxy > 0.40 else 0
    if ctr["v"] >= 10:
        return "loss_of_control", f"vxy={vxy:.3f}", att_gate
    # 位置−参考 >0.60 m
    dev = float(np.linalg.norm(pos - ref))
    if dev > 0.60:
        return "loss_of_control", f"pos_ref_dev={dev:.3f}", att_gate
    # |yaw|>5°
    if abs(eul[2]) > math.radians(5.0):
        return "loss_of_control", f"yaw={math.degrees(eul[2]):.2f}deg", att_gate
    # 水平位置 |xy|>2.2 m（schema §5.2）
    if float(np.linalg.norm(pos[:2])) > UNSAFE_XY:
        return "loss_of_control", f"xy={float(np.linalg.norm(pos[:2])):.3f}", att_gate
    # 机体 z 出 [0.5,2.0]（机体失控，loss_of_control）
    if not (UNSAFE_Z[0] <= pos[2] <= UNSAFE_Z[1]):
        return "loss_of_control", f"body_z={pos[2]:.3f}", att_gate
    # 穿透（仅两类，需几何/力证据）：法向力 >4.0 N 持续 ≥5 帧；
    # 物块 z 跌破支撑面归为脱落（E_SLIP/E_GRASP_MISS），不再算 unsafe。
    fmax = max(fn_f, fn_m)
    ctr["force"] = ctr["force"] + 1 if fmax > 4.0 else 0
    if ctr["force"] >= 5:
        return "penetration", f"fmax={fmax:.2f}N>4N×5", att_gate
    # 超限位：臂关节越软限位 / 夹爪越硬限位
    for j in range(5):
        if q[j] < SOFT[j, 0] or q[j] > SOFT[j, 1]:
            return "limit_violation", f"j{j}={q[j]:.3f}", att_gate
    if q[5] < GRIP_LIM[0] or q[5] > GRIP_LIM[1]:
        return "limit_violation", f"q5={q[5]:.3f}", att_gate
    # 推力分配 100% 饱和持续 ≥30 帧
    ctr["sat"] = ctr["sat"] + 1 if flight.saturated else 0
    if ctr["sat"] >= 30:
        return "limit_violation", "thrust_saturated", att_gate
    return None, "", att_gate


# --------------------------- reset ---------------------------
def reset_trial():
    """显式写根位姿/速度/关节状态复位；回读校验 pos≤2mm、|v|≤1e-3、臂 home≤0.005 rad。"""
    dtype = robot.data.root_state_w.torch.dtype
    root_pose = torch.tensor([[0.0, 0.0, HOVER_Z, 0.0, 0.0, 0.0, 1.0]], dtype=dtype)
    root_vel = torch.zeros(1, 6, dtype=dtype)
    home_pos = torch.from_numpy(HOME.astype(np.float32)).unsqueeze(0)
    home_vel = torch.zeros(1, 6, dtype=torch.float32)
    pay_pose = torch.tensor([[PAYLOAD_INIT[0], PAYLOAD_INIT[1], PAYLOAD_INIT[2],
                              0.0, 0.0, 0.0, 1.0]], dtype=dtype)

    def _write():
        robot.write_root_pose_to_sim(root_pose)
        robot.write_root_velocity_to_sim(root_vel)
        robot.write_joint_state_to_sim(home_pos, home_vel, joint_ids=ids)
        payload.write_root_pose_to_sim(pay_pose)
        payload.write_root_velocity_to_sim(root_vel)
        scene.update(DT)

    _write()
    reset_retry = 0
    readback = {}
    for attempt in range(2):
        pos, eul, lin, ang, q = read_state()
        perr = float(np.linalg.norm(pos - HOVER_REF))
        v = float(np.linalg.norm(lin))
        a = float(np.linalg.norm(ang))
        jerr = float(np.max(np.abs(q[:5] - HOME[:5])))
        readback = dict(pos_err=round(perr, 5), lin_vel=round(v, 6),
                        ang_vel=round(a, 6), joint_err=round(jerr, 5))
        if perr <= 0.002 and v <= 1e-3 and a <= 1e-3 and jerr <= 0.005:
            break
        reset_retry += 1
        _write()

    sink.last = HOME.copy()
    flight.ref[:] = HOVER_REF
    flight.ref_velocity[:] = 0.0
    flight.zi = flight.xi_x = flight.xi_y = 0.0
    channel.g = 1.0
    # 稳定 240 帧（4 s）
    for _ in range(240):
        sink.command(HOME[:5], 1.0)
        flight.ref[:] = HOVER_REF
        apply_physics()
    # D2：稳定后回读物块是否仍在 authored 柱顶；脱柱则补写回柱顶再短稳定一次。
    obj_now = payload_pos().copy()
    if abs(obj_now[2] - POSTTOP_REST_Z) > 0.001:
        payload.write_root_pose_to_sim(pay_pose)
        payload.write_root_velocity_to_sim(root_vel)
        for _ in range(60):
            sink.command(HOME[:5], 1.0)
            flight.ref[:] = HOVER_REF
            apply_physics()
        obj_now = payload_pos().copy()
    # 稳定后回读复核
    pos, eul, lin, ang, q = read_state()
    readback["post_settle"] = dict(
        pos_err=round(float(np.linalg.norm(pos - HOVER_REF)), 5),
        lin_vel=round(float(np.linalg.norm(lin)), 6),
        ang_vel=round(float(np.linalg.norm(ang)), 6),
        joint_err=round(float(np.max(np.abs(q[:5] - HOME[:5]))), 5))
    readback["payload_after_reset_m"] = obj_now.round(5).tolist()
    readback["payload_z_err_mm"] = round(float(abs(obj_now[2] - POSTTOP_REST_Z) * 1000.0), 4)
    readback["payload_xy_err_mm"] = round(float(np.linalg.norm(obj_now[:2] - PAYLOAD_INIT[:2]) * 1000.0), 4)
    readback["reset_retry"] = reset_retry
    readback["reset_ok"] = bool(readback["post_settle"]["pos_err"] <= 0.002
                                and readback["post_settle"]["lin_vel"] <= 1e-3
                                and readback["post_settle"]["joint_err"] <= 0.005)
    return readback


# --------------------------- phase gates ---------------------------
def gate_s0(pos, eul, q, g):
    err = float(np.linalg.norm(pos - HOVER_REF))
    zerr = abs(pos[2] - HOVER_Z)
    att = max(abs(eul[0]), abs(eul[1]))
    jerr = float(np.max(np.abs(q[:5] - HOME[:5])))
    ok = (err <= 0.05 and zerr <= 0.01 and att <= math.radians(1.2)
          and jerr <= 0.02 and g >= 0.95 and np.all(np.isfinite(pos)))
    return ok, dict(pos_err=err, z_err=zerr, att_deg=math.degrees(att),
                     joint_err=jerr, grip_g=g)


def gate_s1(pos, eul, lin):
    xy = float(np.linalg.norm(pos[:2] - S1_PRE[:2]))
    zerr = abs(pos[2] - S1_PRE[2])
    vxy = float(np.linalg.norm(lin[:2]))
    att = max(abs(eul[0]), abs(eul[1]))
    ok = (xy <= 0.05 and zerr <= 0.03 and vxy <= 0.05 and att <= math.radians(1.2))
    return ok, dict(xy_err=xy, z_err=zerr, vxy=vxy, att_deg=math.degrees(att))


def gate_s2(pos, eul, lin, obj_disp, fn_min, stable_streak, fn_max=None):
    # 进场方向 +X：along-track=x，cross-track=y（PREREG §4 S2）
    along = abs(pos[0] - PAYLOAD_INIT[0])
    cross = abs(pos[1] - PAYLOAD_INIT[1])
    att = max(abs(eul[0]), abs(eul[1]))
    fn_gate = fn_min if fn_max is None else fn_max
    ok = (cross < 0.0003 and along < 0.002 and stable_streak >= 60
          and obj_disp <= 0.002 and fn_gate < 0.01 and att <= math.radians(1.2))
    return ok, dict(cross_m=cross, along_m=along, vxy=float(np.linalg.norm(lin[:2])),
                    obj_disp=obj_disp, fn_min=fn_min, att_deg=math.degrees(att),
                    stable=stable_streak)


def gate_s3(q, g):
    jerr = np.abs(q[:5] - Q_PRE[:5])
    margin = 0.05 * (SOFT[:5, 1] - SOFT[:5, 0])
    inside = bool(np.all(q[:5] >= SOFT[:5, 0] + margin) and np.all(q[:5] <= SOFT[:5, 1] - margin))
    ok = (np.max(jerr) <= 0.02 and np.max(jerr) <= 0.05 and inside and g >= 0.90)
    return ok, dict(joint_err=float(np.max(jerr)), inside_limits=inside, grip_g=g)


def gate_s4(fn_min, tau_c, obj_disp, contact_streak, force_peak):
    ok = (fn_min > 0.01 and tau_c <= 0.05 and obj_disp < 0.002
          and contact_streak >= 30 and force_peak <= 4.0)
    return ok, dict(fn_min=fn_min, tau_c=tau_c, obj_disp=obj_disp,
                    contact_streak=contact_streak, force_peak=force_peak)


def gate_s5(landed_streak, arm_rms_transport):
    ok = landed_streak >= 119 and arm_rms_transport <= 0.004
    return ok, dict(landed_streak=landed_streak, arm_rms=arm_rms_transport)


def run_phase(phase, target_ref, desired_arm5, g, gate_fn, obj_ref,
              settle_need=30, grasp_state=False, phase_rows=None):
    """跑单个阶段，返回 (result_dict, abort_code)。"""
    t0 = time.monotonic()
    frames = 0
    stable = 0
    contact_streak = 0
    force_peak = 0.0
    arm_track = []
    landed_streak = 0
    ref = flight.ref.copy()
    last_q = None
    ctr = {"tilt12": 0, "tilt15": 0, "v": 0, "force": 0, "sat": 0}
    while True:
        dt_wall = time.monotonic() - t0
        if dt_wall > TIMEOUT[phase]:
            return dict(phase=phase, exit_criteria_met=False, timeout_hit=True,
                        duration_s=round(dt_wall, 3), fail_code="E_TIMEOUT",
                        residual=None), "E_TIMEOUT"
        # 参考点限速推进（S2 对位段放慢，减小姿态瞬态；不超 0.30/0.25 上限）
        vh, vv = (0.08, 0.08) if phase == "S2" else (MAX_HV, MAX_VV)
        ref = slew_ref(ref, target_ref, DT, vh, vv)
        flight.ref[:] = ref
        sink.command(desired_arm5, g)
        apply_physics()
        pos, eul, lin, ang, q = read_state()
        obj = payload_pos()
        obj_disp = float(np.linalg.norm(obj - obj_ref))
        fn_f, fn_m = contact_forces()
        fn_min = min(fn_f, fn_m)
        tau_c = contact_torque()
        force_peak = max(force_peak, fn_f, fn_m)
        if last_q is not None:
            arm_track.append(float(np.linalg.norm(q[:5] - last_q)))
        last_q = q[:5].copy()

        unsafe, unsafe_detail, att_gate = unsafe_event(pos, eul, lin, q, obj, fn_f, fn_m, ref, ctr, flight)
        if unsafe is not None:
            return dict(phase=phase, exit_criteria_met=False, timeout_hit=False,
                        duration_s=round(dt_wall, 3), fail_code="E_UNSAFE",
                        unsafe=unsafe, unsafe_detail=unsafe_detail,
                        att_gate_1p2_exceeded=bool(att_gate),
                        residual=dict(fn_min=fn_min, obj_disp=obj_disp,
                                      att_gate_1p2_exceeded=bool(att_gate))), "E_UNSAFE"

        # 稳定/接触/落位 streak
        if phase == "S2":
            cond = (abs(pos[1] - PAYLOAD_INIT[1]) < 0.0003
                    and abs(pos[0] - PAYLOAD_INIT[0]) < 0.002)
            stable = stable + 1 if cond else 0
        if phase == "S4":
            contact_streak = contact_streak + 1 if fn_min > 0.01 else 0
        if phase == "S5":
            in_post = (abs(pos[0] - 0.6) <= 0.015 and abs(pos[1] - 2.0) <= 0.015
                       and abs(pos[2] - 1.015) <= 0.010)
            landed_streak = landed_streak + 1 if in_post else 0

        if phase == "S0":
            ok, res = gate_s0(pos, eul, q, g)
        elif phase == "S1":
            ok, res = gate_s1(pos, eul, lin)
        elif phase == "S2":
            ok, res = gate_s2(pos, eul, lin, obj_disp, fn_min, stable, fn_max=max(fn_f, fn_m))
        elif phase == "S3":
            ok, res = gate_s3(q, g)
        elif phase == "S4":
            ok, res = gate_s4(fn_min, tau_c, obj_disp, contact_streak, force_peak)
        else:
            rms = float(np.sqrt(np.mean(np.square(arm_track)))) if arm_track else 0.0
            ok, res = gate_s5(landed_streak, rms)

        frames += 1
        if phase_rows is not None:
            phase_rows.append(dict(frame=frames, t=round(frames * DT, 4),
                                    pos=pos.round(5).tolist(), eul=eul.round(5).tolist(),
                                    lin=lin.round(5).tolist(),
                                    q=q.round(5).tolist(), obj=obj.round(5).tolist(),
                                    fn=[round(fn_f, 5), round(fn_m, 5)], tau=round(tau_c, 5)))
        presence_record(phase, phase)
        if ok:
            res["duration_s"] = round(dt_wall, 3)
            res["frames"] = frames
            res["att_gate_1p2_exceeded"] = bool(att_gate)
            return dict(phase=phase, exit_criteria_met=True, timeout_hit=False,
                        duration_s=round(dt_wall, 3), fail_code=None,
                        att_gate_1p2_exceeded=bool(att_gate),
                        residual=res), None
        if frames > int(TIMEOUT[phase] / DT) + 60:
            res["att_gate_1p2_exceeded"] = bool(att_gate)
            return dict(phase=phase, exit_criteria_met=False, timeout_hit=True,
                        duration_s=round(dt_wall, 3), fail_code="E_TIMEOUT",
                        att_gate_1p2_exceeded=bool(att_gate),
                        residual=res), "E_TIMEOUT"


def _fresh_ctr():
    return {"tilt12": 0, "tilt15": 0, "v": 0, "force": 0, "sat": 0}


def _fail_transition(phase, code, dt_wall, residual, unsafe=None, detail=None, att=False):
    return dict(phase=phase, exit_criteria_met=False, timeout_hit=code == "E_TIMEOUT",
                duration_s=round(dt_wall, 3), fail_code=code,
                unsafe=unsafe, unsafe_detail=detail,
                att_gate_1p2_exceeded=bool(att), residual=residual)


def run_s2_insert(obj_ref, phase_rows, timeout_s=None):
    """闭环横向插入（复刻 yaw90_approach.run + grasp_1p7 锚点 + physical_grasp 高位过境）。

    阶段 A：先抬到高位 → 高位水平平移到 pre 上方 → 垂直下降到 stand-off（目的地
    −0.20·approach），避免手指侧扫物块；阶段 B：逐帧重算工具点，横差 <0.3mm 且
    沿差 <2mm 才以 3mm/s 推进；ref 有界修正 ±6mm；闭合前物移 >2mm 即 E_SLIP
    （非不安全）；稳定 ≥60 帧工具误差 <0.3mm 过门。

    前馈：C2 位置环偏置 b_pos 进 ref（ff）；C1 锚点偏置 b_anchor 进目标工具点。
    timeout_s：主判定冻结 20.0s；production 预算并列 300.0s（不改主判定）。
    """
    if timeout_s is None:
        timeout_s = TIMEOUT["S2"]
    t0 = time.monotonic()
    frames = 0
    stable = 0
    progress = 0.0
    ctr = _fresh_ctr()
    initial_object = payload_pos().copy()
    # D2 复核：S2 入场再次确认物块在柱顶；脱柱直接 E_RESET_FAIL，不硬跑。
    if abs(initial_object[2] - POSTTOP_REST_Z) > 0.001:
        res = dict(initial_object=initial_object.round(5).tolist(),
                   expected_rest=[PAYLOAD_INIT[0], PAYLOAD_INIT[1], POSTTOP_REST_Z],
                   authored_spawn=PAYLOAD_INIT.round(5).tolist(),
                   z_err_mm=round(float(abs(initial_object[2] - POSTTOP_REST_Z) * 1000.0), 4))
        return _fail_transition("S2", "E_RESET_FAIL", 0.0, res), "E_RESET_FAIL"
    # D3 故障注入：首次 S2 人为置 E_SLIP，物块写到地面 spawn，模拟脱柱后状态。
    if INJECT_SLIP["active"] and INJECT_SLIP["armed"] and not INJECT_SLIP["done"]:
        INJECT_SLIP["done"] = True
        gp = torch.tensor([[INJECT_GROUND_SPAWN[0], INJECT_GROUND_SPAWN[1],
                            INJECT_GROUND_SPAWN[2], 0.0, 0.0, 0.0, 1.0]],
                          dtype=robot.data.root_state_w.torch.dtype)
        payload.write_root_pose_to_sim(gp)
        payload.write_root_velocity_to_sim(torch.zeros(1, 6, dtype=gp.dtype))
        scene.update(DT)
        obj_inj = payload_pos().copy()
        res = dict(injected=True, injection="synthetic_E_SLIP_to_ground_spawn",
                   ground_spawn_m=INJECT_GROUND_SPAWN,
                   obj_after_inject_m=obj_inj.round(5).tolist(),
                   obj_disp=round(float(np.linalg.norm(obj_inj - initial_object)), 6),
                   obj_z=float(obj_inj[2]), fn_f=0.0, fn_m=0.0, fn_min=0.0,
                   tau_c=0.0, force_peak=0.0, approach=[1.0, 0.0, 0.0],
                   stable=0, att_deg=0.0)
        return _fail_transition("S2", "E_SLIP", 0.0, res), "E_SLIP"
    pf0 = robot.data.body_pos_w.torch[0, FIXED_BODY].cpu().numpy()
    rf0 = rotation(robot.data.body_quat_w.torch[0, FIXED_BODY].cpu().numpy())
    approach = -rf0[:, 2].copy()
    approach[2] = 0.0
    approach /= max(1e-9, np.linalg.norm(approach))
    tp0 = tool_pose()
    anchor_world = CALIB["b_anchor"]
    if tp0["offset"] is not None:
        dest_base = np.array([float(initial_object[0]), float(initial_object[1]), float(POSTTOP_REST_Z)])
        destination = ff(dest_base + anchor_world - tp0["offset"])
    else:
        destination = ff(GRASP_TARGET.copy())
    # v16 改动(b)：PLANE_Z_CORR 不再施加（常量 L68 保留以便回滚）；
    # 原 destination[2] += PLANE_Z_CORR 注释作废。
    static_y_dumped = False
    static_z_dumped = False
    pre = destination - 0.20 * approach
    force_peak = 0.0
    obj_disp_max = 0.0
    # v18 接触门状态：连续接触计数 / 首触帧 / 未接触帧 / insert 子步起点 / 超时告警标记
    contact_streak = 0
    first_contact_frame = None
    no_contact_count = 0
    t_insert_start = None
    no_contact_alarmed = False

    def _stage(target_ref, phase_tag):
        nonlocal frames, force_peak, obj_disp_max
        dt_wall = time.monotonic() - t0
        if dt_wall > timeout_s:
            return "timeout", None, None
        sink.command(Q_PRE[:5], 0.95)
        flight.ref[:] = target_ref
        apply_physics()
        pos, eul, lin, ang, q = read_state()
        obj = payload_pos()
        obj_disp = float(np.linalg.norm(obj - initial_object))
        obj_disp_max = max(obj_disp_max, obj_disp)
        fn_f, fn_m = contact_forces()
        fn_min = min(fn_f, fn_m)
        tau_c = contact_torque()
        force_peak = max(force_peak, fn_f, fn_m)
        unsafe, unsafe_detail, att_gate = unsafe_event(
            pos, eul, lin, q, obj, fn_f, fn_m, flight.ref, ctr, flight)
        if unsafe is not None:
            return "unsafe", dict(obj_disp=obj_disp, fn_min=fn_min, tau_c=tau_c,
                                  unsafe=unsafe, detail=unsafe_detail, att=att_gate), None
        if obj_disp > 0.002:
            return "slip", dict(obj_disp=obj_disp, obj_z=float(obj[2]), fn_f=fn_f,
                                fn_m=fn_m, fn_min=fn_min, tau_c=tau_c, force_peak=force_peak,
                                approach=approach.round(5).tolist(), stable=stable,
                                att_deg=math.degrees(max(abs(eul[0]), abs(eul[1])))), None
        tp = tool_pose()
        tool = tp["tool_world"]
        desired = initial_object - (0.20 - progress) * approach + anchor_world
        error = desired - tool
        frames += 1
        if phase_rows is not None:
            phase_rows.append(dict(frame=frames, t=round(frames * DT, 4), stage=phase_tag,
                                   pos=pos.round(5).tolist(), eul=eul.round(5).tolist(),
                                   lin=lin.round(5).tolist(), q=q.round(5).tolist(),
                                   obj=obj.round(5).tolist(),
                                   fn=[round(fn_f, 5), round(fn_m, 5)], tau=round(tau_c, 5),
                                   tool=tool.round(5).tolist(), err=error.round(5).tolist(),
                                   progress=round(progress, 4), pre=pre.round(5).tolist()))
        presence_record("S2", phase_tag)
        return "ok", None, (pos, eul, obj, obj_disp, fn_f, fn_m, fn_min, tau_c, tool, error)

    # ---- 阶段 A：高位三段过境（production grasp_1p7 L161-180 压缩版）----
    start = flight.ref.copy()
    high = max(float(start[2]), float(pre[2])) + 0.15
    hp = pre.copy()
    hp[2] = high

    def _smooth(u):
        u = min(1.0, max(0.0, u))
        return u * u * (3 - 2 * u)

    transit_segments = [
        (120, 90, start, np.array([start[0], start[1], high]), "rise"),
        (240, 200, flight.ref.copy(), hp, "horizontal"),
        (120, 90, hp, pre, "descend"),
        (120, 1, pre, pre, "settle"),
    ]
    for n, denom, a, b, tag in transit_segments:
        for i in range(n):
            u = _smooth(i / denom)
            target = a + u * (b - a)
            status, res, _ = _stage(target, tag)
            if status != "ok":
                dt_wall = time.monotonic() - t0
                if status == "timeout":
                    return _fail_transition("S2", "E_TIMEOUT", dt_wall,
                                            dict(obj_disp=obj_disp_max, force_peak=force_peak)), "E_TIMEOUT"
                if status == "unsafe":
                    return _fail_transition("S2", "E_UNSAFE", dt_wall, res,
                                            unsafe=res["unsafe"], detail=res["detail"],
                                            att=res["att"]), "E_UNSAFE"
                return _fail_transition("S2", "E_SLIP", dt_wall, res, att=res.get("att_gate")), "E_SLIP"

    # ---- 阶段 B：闭环横向插入 ----
    while True:
        dt_wall = time.monotonic() - t0
        if dt_wall > timeout_s:
            return _fail_transition("S2", "E_TIMEOUT", dt_wall,
                                    dict(obj_disp=obj_disp_max, force_peak=force_peak,
                                         pre=pre.round(5).tolist(),
                                         destination=destination.round(5).tolist(),
                                         approach=approach.round(5).tolist())), "E_TIMEOUT"
        sink.command(Q_PRE[:5], 0.95)
        apply_physics()
        pos, eul, lin, ang, q = read_state()
        obj = payload_pos()
        obj_disp = float(np.linalg.norm(obj - initial_object))
        obj_disp_max = max(obj_disp_max, obj_disp)
        fn_f, fn_m = contact_forces()
        fn_min = min(fn_f, fn_m)
        tau_c = contact_torque()
        force_peak = max(force_peak, fn_f, fn_m)

        # v18 接触门：insert 子步起算计时；逐帧事件标记与连续计数（max 口径，沿用 v13 未回退 min）。
        if t_insert_start is None:
            t_insert_start = time.monotonic()
        f_max = max(fn_f, fn_m)
        contact_flag = f_max > FN_CONTACT
        if contact_flag:
            contact_streak += 1
            if first_contact_frame is None:
                first_contact_frame = frames
        else:
            contact_streak = 0
            no_contact_count += 1
        # 兜底：T_CONTACT_TIMEOUT 内未检出接触 ⇒ 告警一次；诊断标签 E_NO_CONTACT（门统计映射 E_OTHER），
        # 此后回退原距离门逻辑走完退场，不无限等待。
        if (GATE_SOURCE == "contact" and not no_contact_alarmed and first_contact_frame is None
                and time.monotonic() - t_insert_start > T_CONTACT_TIMEOUT):
            no_contact_alarmed = True

        unsafe, unsafe_detail, att_gate = unsafe_event(
            pos, eul, lin, q, obj, fn_f, fn_m, flight.ref, ctr, flight)
        if unsafe is not None:
            return (_fail_transition("S2", "E_UNSAFE", dt_wall,
                                     dict(fn_min=fn_min, obj_disp=obj_disp, tau_c=tau_c),
                                     unsafe=unsafe, detail=unsafe_detail, att=att_gate),
                    "E_UNSAFE")
        if obj_disp > 0.002:
            res = dict(obj_disp=obj_disp, obj_z=float(obj[2]), fn_f=fn_f, fn_m=fn_m,
                       fn_min=fn_min, tau_c=tau_c, force_peak=force_peak,
                       approach=approach.round(5).tolist(), stable=stable,
                       att_deg=math.degrees(max(abs(eul[0]), abs(eul[1]))))
            return _fail_transition("S2", "E_SLIP", dt_wall, res, att=att_gate), "E_SLIP"

        tp = tool_pose()
        tool = tp["tool_world"]
        desired = initial_object + anchor_world
        error = desired - tool
        along = float(error @ approach)
        cross = error - along * approach
        # cross 闭环（仅横向 y 目标回写）：destination.y 每帧跟随当前物块横向位置。
        # v12 唯一功能改动：y 目标参考点换成 grip_world（两指内表面中点），扣 grip_world_y−root_y；
        # 不硬编码常值、不用 tp0.offset；x/z 一行不动。
        surfaces_ok = tp["surfaces"] is not None
        grip_minus_root_y = float(tp["grip_world"][1] - pos[1])
        destination[1] = float(obj[1] - grip_minus_root_y)
        # v16 改动(a)：z 量点同构 y 行换成 grip（grip_world−root）；不再用 tool offset z。
        grip_minus_root_z = float(tp["grip_world"][2] - pos[2])
        destination[2] = float(obj[2] - grip_minus_root_z)
        if not static_y_dumped:
            static_y = dict(
                frame=frames, t=round(frames * DT, 4),
                obj_y_m=round(float(obj[1]), 6),
                grip_world_y_minus_root_y_mm=round(grip_minus_root_y * 1000.0, 3),
                destination_y_m=round(float(destination[1]), 6),
                dest_minus_obj_y_mm=round((float(destination[1]) - float(obj[1])) * 1000.0, 3),
                surfaces_ok=bool(surfaces_ok),
                note="v12 影子计算：只读 tool_pose()/read_state()，不回写控制量；参考点=grip_world。")
            (OUT / "static_y_dest_v18.json").write_text(jdump(static_y, indent=2), encoding="utf-8")
            log_line(f"[static-y-v12] frame={frames} obj_y={obj[1]:.4f} "
                     f"grip-root_y={grip_minus_root_y*1000:.2f}mm "
                     f"dest-obj={(destination[1]-float(obj[1]))*1000:.2f}mm surfaces_ok={surfaces_ok}")
            static_y_dumped = True
        if not static_z_dumped:
            off_z = float(tp0["offset"][2]) if tp0["offset"] is not None else 0.0
            old_root_z = float(ff(initial_object + anchor_world - tp0["offset"])[2]) + PLANE_Z_CORR
            new_root_z = float(ff(dest_base + anchor_world - tp0["offset"])[2]) + PLANE_Z_CORR
            base_before_z = float(initial_object[2])
            base_after_z = float(POSTTOP_REST_Z)
            static_z = dict(
                frame=frames, t=round(frames * DT, 4),
                obj_z_m=round(float(obj[2]), 6),
                dest_z_before_m=round(old_root_z, 6),
                dest_z_after_m=round(new_root_z, 6),
                dest_minus_obj_z_before_mm=round((old_root_z - float(obj[2])) * 1000.0, 3),
                dest_minus_obj_z_after_mm=round((new_root_z - float(obj[2])) * 1000.0, 3),
                base_minus_obj_z_before_mm=round((base_before_z - float(obj[2])) * 1000.0, 3),
                base_minus_obj_z_after_mm=round((base_after_z - float(obj[2])) * 1000.0, 3),
                grip_z_minus_obj_z_mm=round((float(tp["grip_world"][2]) - float(obj[2])) * 1000.0, 3),
                plane_z_m=round(float(tp["grip_world"][2]), 5),
                dest_minus_obj_y_mm=round((float(destination[1]) - float(obj[1])) * 1000.0, 3),
                surfaces_ok=bool(surfaces_ok),
                note="v16 影子计算：只读 tool_pose()/read_state()，不回写控制量；z 基准 initial_object[2]→POSTTOP_REST_Z；"
                     "dest_z_* 为 root 级 destination[2]（含 +PLANE_Z_CORR）；base_minus_obj_z 为平面对齐量（0.05 闸口径）。")
            (OUT / "static_z_dest_v18.json").write_text(jdump(static_z, indent=2), encoding="utf-8")
            # v16 静态链 record #2（insert 首帧，影子只读）
            off_grip_z2 = float(tp["grip_world"][2] - pos[2])
            off_tool_z2 = float(tp["tool_world"][2] - pos[2])
            target_grip_minus_obj_z2 = (destination[2] + off_grip_z2 - obj[2]) * 1000.0
            chain2 = dict(
                frame=frames, t=round(frames * DT, 4), stage="insert",
                obj_z_mm=round(float(obj[2]) * 1000.0, 3), pos_z_mm=round(float(pos[2]) * 1000.0, 3),
                grip_z_mm=round(float(tp["grip_world"][2]) * 1000.0, 3),
                tool_z_mm=round(float(tp["tool_world"][2]) * 1000.0, 3),
                offset_tool_z_mm=round(off_tool_z2 * 1000.0, 3),
                offset_grip_z_mm=round(off_grip_z2 * 1000.0, 3),
                dest_z_before_m=round(old_root_z, 6), dest_z_after_m=round(float(destination[2]), 6),
                target_grip_z_minus_obj_z_mm=round(target_grip_minus_obj_z2, 3),
                ref_z_m=round(float(flight.ref[2]), 6),
                ref_minus_dest_z_mm=round((float(flight.ref[2]) - float(destination[2])) * 1000.0, 3),
                dest_minus_obj_y_mm=round((float(destination[1]) - float(obj[1])) * 1000.0, 3))
            chain_path = OUT / "static_z_chain_v18.json"
            chain_doc = json.loads(chain_path.read_text(encoding="utf-8")) if chain_path.exists() else dict(records=[])
            chain_doc["records"].append(chain2)
            chain_path.write_text(jdump(chain_doc, indent=2), encoding="utf-8")
            log_line(f"[static-z-v18] frame={frames} obj_z={obj[2]:.4f} "
                     f"base-obj before={(base_before_z-float(obj[2]))*1000:.3f} "
                     f"after={(base_after_z-float(obj[2]))*1000:.3f}mm "
                     f"grip-obj={(float(tp['grip_world'][2])-float(obj[2]))*1000:.3f}mm")
            static_z_dumped = True
        # 改动 1/2：不再外挂增益环；flight.ref 直写目的地，由内环积分收敛。
        # 按工具–物距离分段限速：远段 0.30 / 近段(<60mm) 0.05 / 贴附(<10mm) 0.005 m/s。
        d_tool = float(np.linalg.norm(error))
        v_seg = S2_V_FAR if d_tool > S2_NEAR_M else (S2_V_NEAR if d_tool > S2_TOUCH_M else S2_V_TOUCH)
        dh = destination[:2] - flight.ref[:2]
        nh = float(np.linalg.norm(dh))
        step_h = v_seg * DT
        if nh > step_h:
            dh = dh / nh * step_h
        dz = float(np.clip(destination[2] - flight.ref[2], -step_h, step_h))
        flight.ref[:2] += dh
        flight.ref[2] += dz
        v_cmd = np.array([dh[0] / DT, dh[1] / DT, dz / DT])

        stable = stable + 1 if np.linalg.norm(error) < 0.0003 else 0
        att = max(abs(eul[0]), abs(eul[1]))
        # v16 原距离门（distance 分支，逐字保留供对照/回滚；含 max(fn_f,fn_m)<0.01 栅栏）。
        ok_distance = (np.linalg.norm(cross) < 0.0003 and abs(along) < 0.002 and stable >= 60
              and obj_disp <= 0.002 and max(fn_f, fn_m) < 0.01 and att <= math.radians(1.2))
        # v18 接触门：max(fn_f, fn_m) > FN_CONTACT 连续 FN_STREAK 帧；超时未接触已告警并回退距离门。
        ok_contact = contact_streak >= FN_STREAK
        if GATE_SOURCE == "contact" and not no_contact_alarmed:
            ok = ok_contact
        else:
            ok = ok_distance
        frames += 1
        if phase_rows is not None:
            phase_rows.append(dict(frame=frames, t=round(frames * DT, 4), stage="insert",
                                   pos=pos.round(5).tolist(), eul=eul.round(5).tolist(),
                                   lin=lin.round(5).tolist(), q=q.round(5).tolist(),
                                   obj=obj.round(5).tolist(),
                                   fn=[round(fn_f, 5), round(fn_m, 5)], tau=round(tau_c, 5),
                                   contact_flag=bool(contact_flag), contact_streak=contact_streak,
                                   tool=tool.round(5).tolist(), err=error.round(5).tolist(),
                                   v_cmd=v_cmd.round(5).tolist(),
                                   progress=round(progress, 4), pre=pre.round(5).tolist(),
                                   dest_z=round(float(destination[2]), 6),
                                   ref_z=round(float(flight.ref[2]), 6),
                                   ref_minus_dest_z_mm=round((float(flight.ref[2]) - float(destination[2])) * 1000.0, 3)))
        presence_record("S2", "insert")
        if ok:
            res = dict(cross_m=float(np.linalg.norm(cross)), along_m=abs(along),
                       vxy=float(np.linalg.norm(lin[:2])), obj_disp=obj_disp,
                       fn_min=fn_min, att_deg=math.degrees(att), stable=stable,
                       force_peak=force_peak, frames=frames,
                       gate_source=GATE_SOURCE, contact_flag=bool(contact_flag),
                       contact_streak=contact_streak, first_contact_frame=first_contact_frame,
                       no_contact_count=no_contact_count)
            res["duration_s"] = round(dt_wall, 3)
            return dict(phase="S2", exit_criteria_met=True, timeout_hit=False,
                        duration_s=round(dt_wall, 3), fail_code=None,
                        att_gate_1p2_exceeded=bool(att_gate), residual=res), None
        if frames > int(timeout_s / DT) + 60:
            res = dict(cross_m=float(np.linalg.norm(cross)), along_m=abs(along),
                       obj_disp=obj_disp, fn_min=fn_min, stable=stable, force_peak=force_peak,
                       pre=pre.round(5).tolist(), destination=destination.round(5).tolist(),
                       approach=approach.round(5).tolist(),
                       gate_source=GATE_SOURCE, contact_flag=bool(contact_flag),
                       contact_streak=contact_streak, first_contact_frame=first_contact_frame,
                       no_contact_count=no_contact_count,
                       diag="E_NO_CONTACT" if no_contact_alarmed else None)
            if GATE_SOURCE == "contact" and no_contact_alarmed:
                return _fail_transition("S2", "E_NO_CONTACT", dt_wall, res, att=att_gate), "E_NO_CONTACT"
            return _fail_transition("S2", "E_TIMEOUT", dt_wall, res, att=att_gate), "E_TIMEOUT"


def run_s4_close(obj_ref, phase_rows):
    """柔顺闭合 + GRIP_CENTER 横向闭环 + 接触确认闸。

    闭合前两指间隙都为正且 <1mm 才收爪；GripCompliance 力 admittance + SlipCompensator；
    接触确认：双侧 >0.01N、|τc|≤0.05、物移 <2mm、接触 ≥30 帧、力峰 ≤4N。
    """
    t0 = time.monotonic()
    frames = 0
    contact_streak = 0
    force_peak = 0.0
    obj_disp_max = 0.0
    ctr = _fresh_ctr()
    guard.enabled = True
    guard.target = float(robot.data.joint_pos.torch[0, ids[5]])
    guard.target_force = 1.0
    slip_guard.previous = None
    g = 0.9
    cumulative_corr = np.zeros(3)
    had_contact = False

    while True:
        dt_wall = time.monotonic() - t0
        if dt_wall > TIMEOUT["S4"]:
            code = "E_SLIP" if had_contact else "E_GRASP_MISS"
            return _fail_transition("S4", "E_TIMEOUT", dt_wall,
                                    dict(obj_disp=obj_disp_max, force_peak=force_peak,
                                         contact_streak=contact_streak)), code
        # 臂保持 q_pre；夹爪角由柔顺闸输出
        sink.command(Q_PRE[:5], g)
        apply_physics()
        pos, eul, lin, ang, q = read_state()
        obj = payload_pos()
        obj_disp = float(np.linalg.norm(obj - obj_ref))
        obj_disp_max = max(obj_disp_max, obj_disp)
        fn_f, fn_m = contact_forces()
        fn_min = min(fn_f, fn_m)
        tau_c = contact_torque()
        force_peak = max(force_peak, fn_f, fn_m)
        if fn_min > 0.01:
            had_contact = True

        # 滑移补偿观测（臂/夹持 phase 3,4 武装）
        pf0 = robot.data.body_pos_w.torch[0, FIXED_BODY].cpu().numpy()
        rf0 = rotation(robot.data.body_quat_w.torch[0, FIXED_BODY].cpu().numpy())
        proposed = slip_guard.update((obj - pf0) @ rf0, rf0, [fn_f, fn_m], True, frames * DT)
        guard.target_force = proposed

        unsafe, unsafe_detail, att_gate = unsafe_event(
            pos, eul, lin, q, obj, fn_f, fn_m, flight.ref, ctr, flight)
        if unsafe is not None:
            return (_fail_transition("S4", "E_UNSAFE", dt_wall,
                                     dict(fn_min=fn_min, obj_disp=obj_disp, tau_c=tau_c),
                                     unsafe=unsafe, detail=unsafe_detail, att=att_gate),
                    "E_UNSAFE")

        # 闭合前双侧间隙闸（metrology 内表面交点，非 body 原点距离）
        tp = tool_pose()
        gap_f = gap_m = None
        if tp["surfaces"] is not None and tp["obj_rel_x"] is not None:
            gap_f = tp["obj_rel_x"] - tp["surfaces"][0]
            gap_m = tp["surfaces"][1] - tp["obj_rel_x"]
        # GRIP_CENTER 晚段横向闭环（grasp_1p7 L196-205）
        if tp["surfaces"] is not None and tp["obj_rel_x"] is not None:
            grip_x = (tp["surfaces"][0] + tp["surfaces"][1]) / 2
            err = tp["obj_rel_x"] - grip_x
            if abs(err) < 0.010:
                step_corr = np.clip(rf0[:, 0] * err * 2.0, -0.0008, 0.0008)
                new_cum = cumulative_corr + step_corr
                allowed = np.clip(new_cum, -0.005, 0.005)
                flight.ref[:] += allowed - cumulative_corr
                cumulative_corr = allowed

        # 闭合前闸：双侧间隙都为正且 <1mm 才允许 g 下降；未满足则保持开度继续横向修正。
        gap_ok = (gap_f is not None and gap_m is not None
                  and 0.0 < gap_f < 0.001 and 0.0 < gap_m < 0.001)
        # 柔顺 admittance 输出夹爪角；requested 按 g 斜坡下降
        requested_angle = channel.angle(g)
        actual_angle = float(q[5])
        guarded = guard.update(requested_angle, actual_angle, [fn_f, fn_m])
        sink.command_angle(Q_PRE[:5], guarded)
        if gap_ok or had_contact:
            g = max(0.0, g - GRIP_SLEW)

        contact_streak = contact_streak + 1 if fn_min > 0.01 else 0
        # 接触后物移 >2mm -> E_SLIP
        if had_contact and obj_disp > 0.002:
            res = dict(obj_disp=obj_disp, obj_z=float(obj[2]), fn_f=fn_f, fn_m=fn_m,
                       fn_min=fn_min, tau_c=tau_c, force_peak=force_peak,
                       contact_streak=contact_streak)
            return _fail_transition("S4", "E_SLIP", dt_wall, res, att=att_gate), "E_SLIP"

        ok, res = gate_s4(fn_min, tau_c, obj_disp, contact_streak, force_peak)
        frames += 1
        if phase_rows is not None:
            phase_rows.append(dict(frame=frames, t=round(frames * DT, 4),
                                   pos=pos.round(5).tolist(), eul=eul.round(5).tolist(),
                                   lin=lin.round(5).tolist(), q=q.round(5).tolist(),
                                   obj=obj.round(5).tolist(),
                                   fn=[round(fn_f, 5), round(fn_m, 5)], tau=round(tau_c, 5),
                                   gap_f=round(gap_f, 5) if gap_f is not None else None,
                                   gap_m=round(gap_m, 5) if gap_m is not None else None,
                                   grip_g=g))
        presence_record("S4", "close")
        if ok:
            res["duration_s"] = round(dt_wall, 3)
            res["frames"] = frames
            res["gap_f"] = gap_f
            res["gap_m"] = gap_m
            return dict(phase="S4", exit_criteria_met=True, timeout_hit=False,
                        duration_s=round(dt_wall, 3), fail_code=None,
                        att_gate_1p2_exceeded=bool(att_gate), residual=res), None
        if frames > int(TIMEOUT["S4"] / DT) + 60:
            code = "E_SLIP" if had_contact else "E_GRASP_MISS"
            res["gap_f"] = gap_f
            res["gap_m"] = gap_m
            return _fail_transition("S4", code, dt_wall, res, att=att_gate), code


def run_trial(trial_id, phase_rows_out):
    """单条试验：S0->S5，每阶段最多重试 3 次；不安全(15°口径)立即中止。"""
    INJECT_SLIP["done"] = False
    reset_rb = reset_trial()
    t_trial = time.monotonic()
    transitions = []
    phase_seq = ["S0", "S1", "S2", "S3", "S4", "S5"]
    retry = {p: 0 for p in phase_seq}
    retry_resets = []
    stage_obj_ref = payload_pos().copy()
    fail_code = None
    aborted = None
    reached = "NONE"

    def safe_home():
        for _ in range(120):
            sink.command(HOME[:5], channel.g)
            flight.ref[:] = HOVER_REF
            apply_physics()

    if not reset_rb["reset_ok"]:
        t_auto = time.monotonic() - t_trial
        return dict(
            trial_id=trial_id, success=False, reached="RESET",
            fail_code="E_OTHER", unsafe=None,
            unsafe_15deg=False, att_gate_1p2_exceeded=False,
            T_auto=round(t_auto, 3), T_auto_wall=round(t_auto, 3),
            reset_readback=reset_rb, retries=retry, transitions=[])

    # D2 顺序：①复位已把物块写回 authored 柱顶 → ②写回后才捕获 initial_object →
    # ③断言 |z − 柱顶静置面| ≤1mm；不过则本次尝试直接判 E_RESET_FAIL（诊断标签，
    # 门统计映射 E_OTHER），不硬跑。静置面 POSTTOP_REST_Z=1.015（authored 1.0165 防穿模，
    # 重力下沉 1.5mm 属预期；脱到地面 0.015 差 ~1000mm 即脱柱）。
    initial_object = payload_pos().copy()
    reset_z_err_mm = float(abs(initial_object[2] - POSTTOP_REST_Z) * 1000.0)
    reset_xy_err_mm = float(np.linalg.norm(initial_object[:2] - PAYLOAD_INIT[:2]) * 1000.0)
    reset_assert = dict(authored_spawn_m=PAYLOAD_INIT.round(5).tolist(),
                        expected_rest_m=[PAYLOAD_INIT[0], PAYLOAD_INIT[1], POSTTOP_REST_Z],
                        initial_object_m=initial_object.round(5).tolist(),
                        z_err_mm=round(reset_z_err_mm, 4),
                        xy_err_mm=round(reset_xy_err_mm, 4),
                        z_tol_mm=1.0, passed=bool(reset_z_err_mm <= 1.0))
    if not reset_assert["passed"]:
        t_auto = time.monotonic() - t_trial
        return dict(
            trial_id=trial_id, success=False, reached="RESET",
            fail_code="E_RESET_FAIL", unsafe=None,
            unsafe_15deg=False, att_gate_1p2_exceeded=False,
            T_auto=round(t_auto, 3), T_auto_wall=round(t_auto, 3),
            reset_readback=reset_rb, reset_assert=reset_assert,
            retries=retry, transitions=[])
    stage_obj_ref = initial_object.copy()

    stage = 0
    while stage < len(phase_seq):
        ph = phase_seq[stage]
        if ph == "S0":
            res, abort = run_phase("S0", HOVER_REF, HOME[:5], 1.0, gate_s0,
                                   PAYLOAD_INIT.copy(), phase_rows=phase_rows_out)
        elif ph == "S1":
            transit([0.0, 0.0, 1.45], 2.0, arm5=Q_PRE[:5], g=0.95)
            transit(S1_PRE.tolist(), 6.0, arm5=Q_PRE[:5], g=0.95)
            res, abort = run_phase("S1", CRUISE_REF, Q_PRE[:5], 0.95, gate_s1,
                                   PAYLOAD_INIT.copy(), phase_rows=phase_rows_out)
        elif ph == "S2":
            res, abort = run_s2_insert(PAYLOAD_INIT.copy(), phase_rows_out)
        elif ph == "S3":
            res, abort = run_phase("S3", grasp_destination(), Q_PRE[:5], max(channel.g, 0.90),
                                   gate_s3, PAYLOAD_INIT.copy(), phase_rows=phase_rows_out)
        elif ph == "S4":
            res, abort = run_s4_close(PAYLOAD_INIT.copy(), phase_rows_out)
        else:
            res, abort = run_phase("S5", POST2, Q_PRE[:5], 0.0, gate_s5,
                                   PAYLOAD_INIT.copy(), grasp_state=True,
                                   phase_rows=phase_rows_out)
        transitions.append(res)
        if abort == "E_UNSAFE":
            aborted = res.get("unsafe", "E_UNSAFE")
            fail_code = "E_UNSAFE"
            reached = ph
            break
        if res["exit_criteria_met"]:
            reached = ph
            stage += 1
            continue
        # 失败恢复：回退上一阶段，retry+1，每阶段最多 3 次
        retry[ph] += 1
        if retry[ph] > MAX_RETRY:
            fail_code = res["fail_code"] or "E_OTHER"
            reached = ph
            safe_home()
            break
        # D3 接线：每次重试前必须 reset_trial() 把物块写回柱顶，再重新捕获
        # initial_object（不复用旧值）；断言 reset_ok / z_err≤1mm / xy_err≤1mm，
        # 任一不满足 ⇒ E_RESET_FAIL 并终止本 trial，不降级进下一阶段。
        obj_before = payload_pos().copy()
        rb_retry = reset_trial()
        obj_after = payload_pos().copy()
        z_err_mm = float(abs(obj_after[2] - POSTTOP_REST_Z) * 1000.0)
        xy_err_mm = float(np.linalg.norm(obj_after[:2] - PAYLOAD_INIT[:2]) * 1000.0)
        reset_ok = bool(rb_retry["reset_ok"])
        ev = dict(attempt=retry[ph], phase=ph,
                  frame=(len(REC.records) if REC is not None else None),
                  t_s=round(time.monotonic() - t_trial, 4),
                  before_object_m=obj_before.round(5).tolist(),
                  after_object_m=obj_after.round(5).tolist(),
                  z_err_mm=round(z_err_mm, 4), xy_err_mm=round(xy_err_mm, 4),
                  reset_ok=reset_ok, reset_readback=rb_retry)
        retry_resets.append(ev)
        if not (reset_ok and z_err_mm <= 1.0 and xy_err_mm <= 1.0):
            fail_code = "E_RESET_FAIL"
            reached = ph
            safe_home()
            break
        initial_object = obj_after.copy()
        stage_obj_ref = initial_object.copy()
        stage = max(0, stage - 1)

    t_auto_wall = time.monotonic() - t_trial
    t_auto_control = round(sum(t["duration_s"] for t in transitions), 3)
    success = reached == "S5" and transitions[-1]["exit_criteria_met"]
    att_gate_any = any(t.get("att_gate_1p2_exceeded", False) for t in transitions)
    return dict(
        trial_id=trial_id, success=bool(success), reached=reached,
        fail_code=fail_code, unsafe=aborted,
        unsafe_15deg=fail_code == "E_UNSAFE",
        att_gate_1p2_exceeded=bool(att_gate_any),
        T_auto=t_auto_control, T_auto_wall=round(t_auto_wall, 3),
        reset_readback=reset_rb, retries=retry, transitions=transitions,
        retry_resets=retry_resets)


# --------------------------- gap verification ---------------------------
def verify_arm_tracking():
    """缺口(a)：5 维目标 10s 内各关节 ≤0.02 rad、无稳态下垂。"""
    reset_trial()
    target5 = np.clip(HOME[:5] + np.array([0.10, -0.08, 0.10, -0.08, 0.05]),
                       SOFT[:5, 0], SOFT[:5, 1])
    trace = []
    settle = None
    for f in range(int(10.0 / DT)):
        sink.command(target5, 1.0)
        flight.ref[:] = HOVER_REF
        apply_physics()
        q = robot.data.joint_pos.torch[0, ids].cpu().numpy()
        err = np.max(np.abs(target5 - q[:5]))
        trace.append(dict(t=round(f * DT, 4), err=float(err), q=q[:5].round(5).tolist()))
        if settle is None and err <= 0.02:
            settle = f
    tail = trace[-120:]
    return dict(
        target5=target5.round(5).tolist(),
        settle_frame=settle, settle_s=None if settle is None else round(settle * DT, 3),
        steady_max_err_rad=round(float(max(r["err"] for r in tail)), 5),
        final_err_rad=round(trace[-1]["err"], 5),
        trace=[(round(r["t"], 3), round(r["err"], 5)) for r in trace])


def verify_cruise_steady():
    """缺口(b)：600 帧窗口稳态 |pos-ref|≤0.005m、|vxy|≤0.01m/s。"""
    reset_trial()
    target = np.array([0.20, 0.0, HOVER_Z])
    flight.ref[:] = target
    trace = []
    for f in range(600):
        sink.command(HOME[:5], 1.0)
        apply_physics()
        pos, eul, lin, ang, q = read_state()
        err = float(np.linalg.norm(pos - target))
        trace.append(dict(t=round(f * DT, 4), err=err, vxy=float(np.linalg.norm(lin[:2]))))
    tail = trace[-120:]
    return dict(
        target=target.round(5).tolist(), frames=len(trace),
        steady_err_m=round(float(np.mean([r["err"] for r in tail])), 5),
        steady_vxy=round(float(np.mean([r["vxy"] for r in tail])), 5),
        final_err_m=round(trace[-1]["err"], 5),
        trace=[(round(r["t"], 3), round(r["err"], 5), round(r["vxy"], 5)) for r in trace])


# --------------------------- bias calibration (Run-4) ---------------------------
C2_SETPOINTS = [(0.0, 0.5, HOVER_Z), (0.0, 1.0, HOVER_Z), (0.0, 1.5, HOVER_Z),
                (-0.20, 2.0, HOVER_Z), (0.20, 2.0, HOVER_Z)]
C1_PROGRESS = [0.20, 0.15, 0.10]


def _fly_and_hold(target, max_frames=1800, arm5=None, g=0.95, settle=120,
                  arrive_tol=0.005, v_tol=0.01):
    """限速 ramp ref 到 target，到位且 |vxy|<v_tol 记收敛帧；末 settle 帧均值位置/速度。

    阶跃直给 ref 会被位置环大误差饱和、出现未到位的跟踪滞后（Run-4 首轮标定实测
    y=2.0 滞后 137mm、vxy 0.041），故必须 ramp + 等收敛后再判稳态常值偏置。
    """
    if arm5 is None:
        arm5 = Q_PRE[:5]
    target = np.asarray(target, dtype=np.float64)
    ref = flight.ref.copy()
    samples_pos, samples_vel = [], []
    converge = None
    for f in range(max_frames):
        ref = slew_ref(ref, target, DT)
        flight.ref[:] = ref
        sink.command(arm5, g)
        apply_physics()
        pos, _, lin, _, _ = read_state()
        samples_pos.append(pos.copy())
        samples_vel.append(lin.copy())
        if converge is None and np.linalg.norm(pos - target) < arrive_tol \
                and np.linalg.norm(lin[:2]) < v_tol:
            converge = f
    arr = np.asarray(samples_pos)
    varr = np.asarray(samples_vel)
    tail = arr[-settle:]
    tailv = varr[-settle:]
    mean_pos = tail.mean(0)
    mean_vel = tailv.mean(0)
    return dict(mean_pos=mean_pos, mean_vel=mean_vel,
                converged=converge is not None,
                converge_s=None if converge is None else round(converge * DT, 3),
                final_err=round(float(np.linalg.norm(arr[-1] - target)), 5),
                vxy=round(float(np.linalg.norm(mean_vel[:2])), 5),
                frames=len(arr))


def calibrate():
    """C1 锚点几何偏置 + C2 位置环稳态偏置；收敛后才判常值偏置并前馈补偿。

    C2：臂保持 q_pre（同抓取 CoM），5 个 setpoint；限速 ramp 到位、等 |vxy|<0.01 收敛后
        测 pos−ref。stub 增益已与 teleop L328-329 逐值一致，排除 (b) 对齐参数；仅当多数
        点收敛、方向一致且 mm 级残余时选 (a) 逐轴前馈，否则记为未收敛/控制律带宽，不前馈。
    C1：3 个高位 stand-off 进度点（z=1.30，避免下降推落物块），收敛后 tool_world 与物块
        中心比，分解 along/cross/depth；std(along)<0.5mm 且全部收敛才判常值锚点偏置。
    """
    # ---------- C2：位置环稳态偏置 ----------
    c2_rows = []
    for ref_t in C2_SETPOINTS:
        reset_trial()
        hold = _fly_and_hold(ref_t)
        bias = hold["mean_pos"] - np.asarray(ref_t, dtype=np.float64)
        c2_rows.append(dict(
            ref=list(ref_t), mean_pos=hold["mean_pos"].round(6).tolist(),
            bias=bias.round(6).tolist(), bias_mm=(bias * 1000).round(3).tolist(),
            converged=hold["converged"], converge_s=hold["converge_s"],
            vxy=hold["vxy"], final_err_m=hold["final_err"], frames=hold["frames"],
            steady_err_m=round(float(np.linalg.norm(bias)), 5)))
    conv_rows = [r for r in c2_rows if r["converged"]]
    bias_mat = np.asarray([r["bias"] for r in conv_rows]) if conv_rows else np.zeros((1, 3))
    b_pos = bias_mat.mean(0)
    b_pos_std = bias_mat.std(0)
    sign_consistent = []
    for ax in range(3):
        nz = [np.sign(v) for v in bias_mat[:, ax] if v != 0]
        sign_consistent.append(bool(len(nz) >= 3 and abs(sum(nz)) == len(nz)))
    enough_conv = len(conv_rows) >= 4
    mean_abs_mm = float(np.mean(np.abs(b_pos)) * 1000)
    if enough_conv and all(sign_consistent[:2]) and 0.5 <= mean_abs_mm <= 12.0:
        c2_choice = "feedforward"
    elif not enough_conv:
        c2_choice = "not_converged_no_ff"
    else:
        c2_choice = "bias_not_consistent_no_ff"
    CALIB["b_pos"] = b_pos if c2_choice == "feedforward" else np.zeros(3)
    CALIB["c2"] = dict(
        setpoints=c2_rows, converged_count=len(conv_rows),
        b_pos_mean=b_pos.round(6).tolist(), b_pos_mean_mm=(b_pos * 1000).round(3).tolist(),
        b_pos_std_mm=(b_pos_std * 1000).round(3).tolist(),
        sign_consistent=sign_consistent, choice=c2_choice,
        reason="stub KP_P/KI_P/KP_V/VCLAMP/KPA/KDA/KPY 与 teleop L328-329 逐值一致，"
               "排除增益写错/漏积分；阶跃未到位滞后不计入常值偏置，仅收敛后方向一致的 mm 级残余前馈")

    # ---------- C1：锚点几何偏置（高位 stand-off，避免推落物块）----------
    reset_trial()
    for _ in range(180):
        sink.command(Q_PRE[:5], 0.95)
        flight.ref[:] = HOVER_REF
        apply_physics()
    obj0 = payload_pos()
    pf0 = robot.data.body_pos_w.torch[0, FIXED_BODY].cpu().numpy()
    rf0 = rotation(robot.data.body_quat_w.torch[0, FIXED_BODY].cpu().numpy())
    approach = -rf0[:, 2].copy()
    approach[2] = 0.0
    approach /= max(1e-9, np.linalg.norm(approach))
    cross_axis = np.array([-approach[1], approach[0], 0.0])

    c1_rows = []
    for p in C1_PROGRESS:
        reset_trial()
        standoff = obj0 - p * approach
        standoff[2] = HOVER_Z
        hold = _fly_and_hold(standoff)
        tool_samples, obj_samples = [], []
        for _ in range(120):
            sink.command(Q_PRE[:5], 0.95)
            apply_physics()
            tp = tool_pose()
            tool_samples.append(tp["tool_world"])
            obj_samples.append(payload_pos())
        tool = np.asarray(tool_samples).mean(0)
        obj = np.asarray(obj_samples).mean(0)
        e = obj - tool
        e_corr = e - CALIB["b_pos"]
        along = float(e_corr @ approach)
        cross = float(e_corr @ cross_axis)
        depth = float(e_corr[2])
        c1_rows.append(dict(
            progress=p, standoff=standoff.round(6).tolist(), converged=hold["converged"],
            converge_s=hold["converge_s"], vxy=hold["vxy"],
            tool=tool.round(6).tolist(), obj=obj.round(6).tolist(),
            e_world=e.round(6).tolist(), e_corr=e_corr.round(6).tolist(),
            b_along_mm=round(along * 1000, 3),
            b_cross_mm=round(cross * 1000, 3),
            b_depth_mm=round(depth * 1000, 3)))
    valid = [r for r in c1_rows if r["converged"]]
    if len(valid) == len(c1_rows):
        alongs = np.array([r["b_along_mm"] for r in c1_rows])
        crosss = np.array([r["b_cross_mm"] for r in c1_rows])
        depths = np.array([r["b_depth_mm"] for r in c1_rows])
        along_std_mm = float(alongs.std())
        anchor_constant = bool(along_std_mm < 0.5)
        b_along, b_cross, b_depth = alongs.mean() / 1000, crosss.mean() / 1000, depths.mean() / 1000
        if anchor_constant:
            b_anchor = b_along * approach + b_cross * cross_axis + b_depth * np.array([0, 0, 1.0])
        else:
            b_anchor = np.zeros(3)
            CALIB["notes"].append(f"C1 along std={along_std_mm:.3f}mm≥0.5mm，非常值偏置，未做锚点前馈")
    else:
        alongs = crosss = depths = np.array([0.0])
        along_std_mm = float("nan")
        anchor_constant = False
        b_anchor = np.zeros(3)
        CALIB["notes"].append(f"C1 仅 {len(valid)}/{len(c1_rows)} 点收敛，锚点偏置不可分离，未做锚点前馈")
    CALIB["b_anchor"] = b_anchor
    CALIB["c1"] = dict(
        points=c1_rows, approach=approach.round(6).tolist(), cross_axis=cross_axis.round(6).tolist(),
        b_along_mm=round(float(alongs.mean()), 3) if len(valid) == len(c1_rows) else None,
        b_cross_mm=round(float(crosss.mean()), 3) if len(valid) == len(c1_rows) else None,
        b_depth_mm=round(float(depths.mean()), 3) if len(valid) == len(c1_rows) else None,
        b_along_std_mm=(round(along_std_mm, 3) if anchor_constant or len(valid) == len(c1_rows) else None),
        b_cross_std_mm=(round(float(crosss.std()), 3) if len(valid) == len(c1_rows) else None),
        b_depth_std_mm=(round(float(depths.std()), 3) if len(valid) == len(c1_rows) else None),
        anchor_constant_bias=anchor_constant,
        b_anchor_world=b_anchor.round(6).tolist())
    return CALIB


def _anchor_destination():
    """复刻 grasp_1p7 L139-147：固定指内表面锚点补偿后的机体目的地。"""
    obj0 = payload_pos()
    try:
        metro = FingerMetrology(sim.stage, "/World/envs/env_0/Follower")
        hits = metro.intersections(metro.geometry["gripper"], GRIP_DEPTH)
        inner = float(hits.max())
        local = np.array([inner + PAYLOAD_SIZE / 2 + .005, 0., -GRIP_DEPTH])
        pf = robot.data.body_pos_w.torch[0, FIXED_BODY].cpu().numpy()
        rf = rotation(robot.data.body_quat_w.torch[0, FIXED_BODY].cpu().numpy())
        root = robot.data.root_pos_w.torch[0].cpu().numpy()
        dest = obj0 - (pf + rf @ local - root)
        dest[2] += PLANE_Z_CORR  # 改动 3：闭合平面高度补偿
        return dest
    except Exception:  # noqa: BLE001
        return GRASP_TARGET.copy()


def measure_grasp_geometry():
    """Run-5 几何量（grasp_geometry_v5.json）：

    1. 工具系沿轴到两指闭合平面的距离（mm），与 GRIP_DEPTH=0.08 m 比；
    2. 闭合平面相对物块中心的 z 偏移（目标 |Δz|≤2 mm）；
    3. 满开（g=1）两指内表面净开口宽度（mm），要求 ≥30+2=32 mm。
    """
    reset_trial()
    for _ in range(int(3.0 / DT)):
        flight.ref[:] = ff(HOVER_REF)
        sink.command(Q_PRE[:5], 1.0)
        apply_physics()
    destination = _anchor_destination()
    for _ in range(int(8.0 / DT)):
        flight.ref[:] = destination
        sink.command(Q_PRE[:5], 1.0)
        apply_physics()
        if np.linalg.norm(read_state()[0] - destination) < 0.02:
            break

    obj = payload_pos()
    pf = robot.data.body_pos_w.torch[0, FIXED_BODY].cpu().numpy()
    rf = rotation(robot.data.body_quat_w.torch[0, FIXED_BODY].cpu().numpy())
    tp = tool_pose()
    surfaces = tp["surfaces"]
    if surfaces is None:
        return dict(measured=False, reason="inner_surfaces None")

    fmax, mmin = surfaces
    open_width_mm = round((mmin - fmax) * 1000.0, 3)
    grip_world = tp["grip_world"]
    # 固定指机体原点 → 闭合平面中心，在固定指 local z 轴（开闭合法向）上的投影距离
    plane_vec = grip_world - pf
    depth_axis = float(plane_vec @ rf[:, 2])
    depth_plane_mm = round(abs(depth_axis) * 1000.0, 3)
    configured_depth_mm = round(GRIP_DEPTH * 1000.0, 3)
    depth_delta_mm = round(depth_plane_mm - configured_depth_mm, 3)
    z_delta_mm = round((grip_world[2] - obj[2]) * 1000.0, 3)
    open_ok = bool(open_width_mm >= (PAYLOAD_SIZE * 1000.0 + 2.0))

    return dict(
        measured=True,
        grip_center_depth_m=GRIP_DEPTH,
        tool_to_plane_depth_mm=depth_plane_mm,
        configured_depth_mm=configured_depth_mm,
        depth_delta_vs_0p08_mm=depth_delta_mm,
        plane_z_delta_vs_object_mm=z_delta_mm,
        plane_z_within_2mm=bool(abs(z_delta_mm) <= 2.0),
        plane_z_within_half_mm=bool(abs(z_delta_mm) <= 0.5),
        open_width_mm=open_width_mm,
        object_size_mm=PAYLOAD_SIZE * 1000.0,
        open_width_required_mm=PAYLOAD_SIZE * 1000.0 + 2.0,
        open_width_ok=open_ok,
        surfaces_fmax_m=round(fmax, 5), surfaces_mmin_m=round(mmin, 5),
        grip_world=grip_world.round(5).tolist(), object_pos=obj.round(5).tolist(),
        destination=destination.round(5).tolist())


def verify_s2_ring():
    """Run-5 比例环验收：先就位，再故意注入 4mm 沿差，计时 ≤3s 收敛到门限。

    门限同 S2：cross<0.3mm、along<2.0mm、stable≥60 帧；记录 k、收敛秒数、末残差。
    """
    reset_trial()
    for _ in range(int(3.0 / DT)):
        flight.ref[:] = ff(HOVER_REF)
        sink.command(Q_PRE[:5], 0.95)
        apply_physics()
    transit(ff([0.0, 0.0, 1.45]).tolist(), 2.0, arm5=Q_PRE[:5], g=0.95)
    transit(ff(S1_PRE).tolist(), 6.0, arm5=Q_PRE[:5], g=0.95)
    # 先飞到锚点目的地并稳定，作为已对齐起点；再注入 4mm 沿差（验收口径）。
    destination = _anchor_destination()
    arrived = False
    for _ in range(int(12.0 / DT)):
        flight.ref[:] = destination
        sink.command(Q_PRE[:5], 0.95)
        apply_physics()
        if np.linalg.norm(read_state()[0] - destination) < 0.03:
            arrived = True
            break
    for _ in range(60):
        sink.command(Q_PRE[:5], 0.95)
        apply_physics()

    pf0 = robot.data.body_pos_w.torch[0, FIXED_BODY].cpu().numpy()
    rf0 = rotation(robot.data.body_quat_w.torch[0, FIXED_BODY].cpu().numpy())
    approach = -rf0[:, 2].copy()
    approach[2] = 0.0
    approach /= max(1e-9, np.linalg.norm(approach))
    desired = payload_pos().copy()
    tp_pre = tool_pose()
    pre_err = float(np.linalg.norm(desired - tp_pre["tool_world"]))
    dump_pose = dict(
        pf=pf0.round(6).tolist(),
        rf_col_x=rf0[:, 0].round(6).tolist(),
        rf_col_y=rf0[:, 1].round(6).tolist(),
        rf_col_z=rf0[:, 2].round(6).tolist(),
        local=(None if tp_pre["local"] is None else np.asarray(tp_pre["local"]).round(6).tolist()),
        tool_world=np.asarray(tp_pre["tool_world"]).round(6).tolist(),
        grip_world=(None if tp_pre["grip_world"] is None else np.asarray(tp_pre["grip_world"]).round(6).tolist()),
        surfaces=tp_pre["surfaces"],
        desired=desired.round(6).tolist(),
        destination=np.asarray(destination).round(6).tolist(),
        approach=approach.round(6).tolist())
    # 注入 +4mm 沿差，等 30 帧让机体滞后形成真实 4mm 工具误差
    flight.ref[:] += 0.004 * approach
    for _ in range(30):
        sink.command(Q_PRE[:5], 0.95)
        apply_physics()

    t0 = time.monotonic()
    stable = 0
    settle = None
    trace = []
    for f in range(int(3.0 / DT) + 60):
        sink.command(Q_PRE[:5], 0.95)
        apply_physics()
        pos, eul, lin, ang, q = read_state()
        tp = tool_pose()
        grip = tp["tool_world"]
        error = desired - grip
        along = float(error @ approach)
        cross = error - along * approach
        # 改动 1/2：直写 ref + 内环收敛，按距离分段限速，无外挂增益环。
        d_tool = float(np.linalg.norm(error))
        v_seg = S2_V_FAR if d_tool > S2_NEAR_M else (S2_V_NEAR if d_tool > S2_TOUCH_M else S2_V_TOUCH)
        dh = destination[:2] - flight.ref[:2]
        nh = float(np.linalg.norm(dh))
        step_h = v_seg * DT
        if nh > step_h:
            dh = dh / nh * step_h
        dz = float(np.clip(destination[2] - flight.ref[2], -step_h, step_h))
        flight.ref[:2] += dh
        flight.ref[2] += dz
        v_cmd = np.array([dh[0] / DT, dh[1] / DT, dz / DT])
        ok_now = (np.linalg.norm(cross) < 0.0003 and abs(along) < 0.002)
        stable = stable + 1 if ok_now else 0
        trace.append(dict(t=round(f * DT, 4),
                          cross_mm=round(float(np.linalg.norm(cross) * 1000), 3),
                          along_mm=round(abs(along) * 1000, 3), stable=stable))
        if settle is None and stable >= 60:
            settle = time.monotonic() - t0
        if time.monotonic() - t0 > 3.0 and settle is not None:
            break
    tail = trace[-1]
    return dict(
        control="direct_ref_inner_loop", injected_offset_mm=4.0, budget_s=3.0,
        segment_speeds=dict(far=S2_V_FAR, near=S2_V_NEAR, touch=S2_V_TOUCH),
        arrived_at_destination=bool(arrived),
        pre_injection_err_mm=round(pre_err * 1000.0, 3),
        settle_s=None if settle is None else round(settle, 3),
        converged=settle is not None,
        final_cross_mm=tail["cross_mm"], final_along_mm=tail["along_mm"],
        final_stable=tail["stable"],
        v_limits=dict(horizontal=MAX_HV, vertical=MAX_VV),
        pose_dump=dump_pose,
        trace=[(r["t"], r["cross_mm"], r["along_mm"]) for r in trace])


# --------------------------- metrology runtime probe (step3 单指单测) ---------------------------
def _metro_bounds(tris):
    arr = np.asarray(tris).reshape(-1, 3)
    return arr.min(0).round(6).tolist(), arr.max(0).round(6).tolist()


def _body_snap(i, body_name):
    from pxr import UsdGeom, Gf  # noqa: E402
    from isaaclab.utils.math import matrix_from_quat, quat_error_magnitude  # noqa: E402
    pos = robot.data.body_pos_w.torch[0, i].cpu().numpy()
    quat = robot.data.body_quat_w.torch[0, i].cpu().numpy()
    R = rotation(quat)
    R_trust = matrix_from_quat(torch.from_numpy(quat).unsqueeze(0).to(dtype=torch.float32)).squeeze(0).numpy()
    R_diff = float(np.max(np.abs(R - R_trust)))
    # USD prim 世界姿态对拍（运行时 stage）：直接比对旋转矩阵，绕开 pxr 四元数提取
    prim_path = f"/World/envs/env_0/Follower/base_link/MountedArm/SO101/{body_name}"
    err_xyzw = err_wxyz = None
    usd_R = None
    try:
        cache = UsdGeom.XformCache()
        prim = sim.stage.GetPrimAtPath(prim_path)
        m = cache.GetLocalToWorldTransform(prim)
        Ru = np.array([[m[i][j] for j in range(3)] for i in range(3)], dtype=float)

        def _ang(Ra, Rb):
            tr = float(np.trace(Ra.T @ Rb))
            tr = min(max(tr, -1.0), 3.0)
            return float(np.arccos((tr - 1.0) / 2.0))

        err_xyzw = _ang(R, Ru)
        q_wxyz = np.array([quat[3], quat[0], quat[1], quat[2]])
        err_wxyz = _ang(rotation(q_wxyz), Ru)
        usd_R = Ru.round(6).tolist()
    except Exception as e:  # noqa: BLE001
        usd_R = f"lookup-failed: {e!r}"
    return dict(pos=pos.round(6).tolist(), quat_xyzw=quat.round(6).tolist(),
                R_diag=np.diag(R).round(6).tolist(),
                R_vs_isaaclab_matrix_maxdiff=round(R_diff, 8),
                usd_world_R=usd_R,
                err_vs_usd_rad_if_xyzw=(None if err_xyzw is None else round(err_xyzw, 6)),
                err_vs_usd_rad_if_wxyz=(None if err_wxyz is None else round(err_wxyz, 6)))


def metrology_probe():
    """两指分开对拍：body_names / geometry 键、body 位姿、body 系内表面交点、
    平移不变性、满开净宽。纯诊断，不改控制律、不判静态闸。"""
    reset_trial()
    snap = {}
    # 臂预置 q_pre、夹爪满开，悬停稳定
    for _ in range(int(2.0 / DT)):
        flight.ref[:] = ff(HOVER_REF)
        sink.command(Q_PRE[:5], 1.0)
        apply_physics()

    geo_keys = list(METRO.geometry.keys()) if METRO else []
    geo_bounds = {}
    for k, tris in METRO.geometry.items():
        lo, hi = _metro_bounds(tris)
        geo_bounds[k] = dict(n_tris=int(len(tris)), body_min=lo, body_max=hi)

    def _inner_fixed():
        f = METRO.intersections(METRO.geometry["gripper"], GRIP_DEPTH)
        return f

    def _inner_moving_raw():
        m = METRO.intersections(METRO.geometry["moving_jaw_so101_v1"], GRIP_DEPTH)
        return m

    fA = _inner_fixed()
    mA = _inner_moving_raw()
    surfacesA = inner_surfaces()
    snap["pose_A_hover"] = dict(
        fixed=_body_snap(FIXED_BODY, "gripper"), moving=_body_snap(MOVING_BODY, "moving_jaw_so101_v1"),
        fixed_inner_x_mm=(round(float(fA.max()) * 1000, 3) if len(fA) else None,
                          round(float(fA.min()) * 1000, 3) if len(fA) else None),
        moving_inner_x_mm=(round(float(mA.max()) * 1000, 3) if len(mA) else None,
                           round(float(mA.min()) * 1000, 3) if len(mA) else None),
        surfaces_fmax_m=None if surfacesA is None else round(float(surfacesA[0]), 5),
        surfaces_mmin_m=None if surfacesA is None else round(float(surfacesA[1]), 5),
    )

    # 位姿 B：已知平移 +50 mm x，稳定后 body 系内表面交点应平移不变（原点/帧校验）
    targetB = ff([HOVER_REF[0] + 0.05, HOVER_REF[1], HOVER_REF[2]])
    for _ in range(int(3.0 / DT)):
        flight.ref[:] = targetB
        sink.command(Q_PRE[:5], 1.0)
        apply_physics()
    fB = _inner_fixed()
    mB = _inner_moving_raw()
    surfacesB = inner_surfaces()
    snap["pose_B_translate_50mm_x"] = dict(
        fixed=_body_snap(FIXED_BODY, "gripper"), moving=_body_snap(MOVING_BODY, "moving_jaw_so101_v1"),
        fixed_inner_x_mm=(round(float(fB.max()) * 1000, 3) if len(fB) else None,
                          round(float(fB.min()) * 1000, 3) if len(fB) else None),
        moving_inner_x_mm=(round(float(mB.max()) * 1000, 3) if len(mB) else None,
                           round(float(mB.min()) * 1000, 3) if len(mB) else None),
        surfaces_fmax_m=None if surfacesB is None else round(float(surfacesB[0]), 5),
        surfaces_mmin_m=None if surfacesB is None else round(float(surfacesB[1]), 5),
    )

    # 平移不变性（body 系固定指内表面 x 极值在 A/B 两档之差，mm）
    def _maxmm(a):
        return None if a is None else a[0]
    inv = None
    if len(fA) and len(fB):
        inv = round(abs(float(fB.max()) - float(fA.max())) * 1000, 3)

    open_width_runtime = None
    if surfacesA is not None:
        open_width_runtime = round(float(surfacesA[1] - surfacesA[0]) * 1000, 3)

    # USD 真值对照（step1b，离线已落盘）
    usd = None
    usd_path = OUT / "usd_truth_step1b.json"
    if usd_path.exists():
        usd = json.loads(usd_path.read_text(encoding="utf-8"))

    verdict = dict(
        body_names=BODY_NAMES,
        metro_geometry_keys=geo_keys,
        fixed_body_name="gripper", moving_body_name="moving_jaw_so101_v1",
        key_match=set(geo_keys) == {"gripper", "moving_jaw_so101_v1"},
        geo_bounds=geo_bounds,
        translation_invariant_fixed_inner_x_mm=inv,
        runtime_open_width_mm_g1=open_width_runtime,
        usd_rest_width_mm=None if not usd else usd["_open_width"]["usd_width_mm"],
        usd_vs_runtime_diff_mm=None if (usd is None or open_width_runtime is None)
        else round(abs(open_width_runtime - usd["_open_width"]["usd_width_mm"]), 3),
        note="rest/bind 位姿与运行时 g=1 位姿不同，USD rest 宽度仅并列，不作通过判据；"
             "平移不变性 ≤2mm、法向 ≤1° 为单指单测门限。",
        snap=snap,
    )
    return verdict


# --------------------------- H1 静态探针（wrist_roll 两档三轴） ---------------------------
def h1_probe():
    """H1 静态实验：臂固定 q_pre（仅 wrist_roll=关节 4 变档），夹爪满开、物块不动。
    roll 取 0 与 π/2 两档，逐档稳定后采样 grip_world − 物块中心 x/y/z 三分量。
    纯静态诊断：不跑长程、不放量、不改控制律/限速/门槛/复位。"""
    reset_trial()
    rolls = [("roll_0", 0.0), ("roll_pi2", math.pi / 2.0)]
    settle_frames = int(2.0 / DT)
    sample_frames = 30
    obj_start = payload_pos().copy()
    sides = {}
    for tag, roll in rolls:
        arm5 = Q_PRE[:5].copy()
        arm5[4] = roll
        for _ in range(settle_frames):
            flight.ref[:] = ff(HOVER_REF)
            sink.command(arm5, 1.0)
            apply_physics()
        rels, grips, mids, resids, qs = [], [], [], [], []
        for _ in range(sample_frames):
            flight.ref[:] = ff(HOVER_REF)
            sink.command(arm5, 1.0)
            apply_physics()
            obj = payload_pos()
            tp = tool_pose()
            mid = surface_midpoint_world()
            if tp["grip_world"] is None or mid is None:
                continue
            rel = (tp["grip_world"] - obj) * 1000.0
            resid = (np.asarray(tp["grip_world"]) - mid["mid_world"]) * 1000.0
            rels.append(rel)
            grips.append(np.asarray(tp["grip_world"]) * 1000.0)
            mids.append(mid["mid_world"] * 1000.0)
            resids.append(resid)
            qs.append(read_state()[4][:5])
        arr = np.asarray(rels); garr = np.asarray(grips)
        marr = np.asarray(mids); rarr = np.asarray(resids); qarr = np.asarray(qs)
        obj_end = payload_pos().copy()
        sides[tag] = dict(
            roll_rad=round(roll, 6),
            arm5=arm5.round(5).tolist(),
            grip_world_mean_mm=garr.mean(0).round(4).tolist(),
            mid_surface_world_mean_mm=marr.mean(0).round(4).tolist(),
            residual_grip_minus_mid_mm=rarr.mean(0).round(4).tolist(),
            residual_std_mm=rarr.std(0).round(4).tolist(),
            residual_norm_mm=round(float(np.linalg.norm(rarr.mean(0))), 4),
            rel_grip_minus_obj_mean_mm=arr.mean(0).round(4).tolist(),
            rel_std_mm=arr.std(0).round(4).tolist(),
            q_arm5_mean_rad=qarr.mean(0).round(5).tolist(),
            obj_start_m=obj_start.round(5).tolist(),
            obj_end_m=obj_end.round(5).tolist(),
            obj_disp_mm=round(float(np.linalg.norm(obj_end - obj_start)) * 1000.0, 4),
            n=len(rels))
    m0 = np.asarray(sides["roll_0"]["rel_grip_minus_obj_mean_mm"])
    m1 = np.asarray(sides["roll_pi2"]["rel_grip_minus_obj_mean_mm"])
    diff = (m1 - m0).round(4)
    sides["roll_pi2_minus_roll_0"] = dict(
        grip_minus_obj_diff_mm=diff.tolist(),
        note="此差是腕转 90° 工具点绕轴走弧的必然物理（半径≈42.6mm），不作为 H1 判据。")
    TOL = 2.0
    n0 = sides["roll_0"]["residual_norm_mm"]
    n1 = sides["roll_pi2"]["residual_norm_mm"]
    if n0 <= TOL and n1 <= TOL:
        verdict = "exclude_H1"
        verdict_note = "两档 grip_world 与实测两指内表面中点残差模长均 ≤2mm：深度方向与工具轴一致，H1 排除。"
    elif n0 <= TOL < n1:
        verdict = "support_H1"
        verdict_note = "roll=0 档残差 ≤2mm，仅 π/2 档残差 ≈20mm 量级：深度轴在旋转后取错，H1 支持。"
    else:
        verdict = "not_applicable_basic"
        verdict_note = "两档残差都 ≈20mm 量级：深度基准本身错，H1 不适用/更基础问题。"
    sides["h1_decision"] = dict(residual_tol_mm=TOL,
        roll0_residual_xyz_mm=sides["roll_0"]["residual_grip_minus_mid_mm"],
        roll_pi2_residual_xyz_mm=sides["roll_pi2"]["residual_grip_minus_mid_mm"],
        roll0_residual_norm_mm=n0, roll_pi2_residual_norm_mm=n1,
        verdict=verdict, note=verdict_note)
    note = ("H1 判据为一致性：grip_world_computed 与实测两指内表面中点 mid_surface 残差三轴；"
            "两档 ≤2mm 排除，仅 π/2 档 ~20mm 支持，两档都 ~20mm 不适用。腕转工具点走弧的变化量不计入。")
    return dict(probe="h1", roll_levels=["roll_0", "roll_pi2"], q_pre=Q_PRE[:5].round(5).tolist(),
                fixed_joints="arm5[0:4] 与夹爪保持 q_pre / g=1.0，仅关节 4 wrist_roll 变档",
                sides=sides, verdict=verdict, note=note)


# --------------------------- D1 对照探针（快照法 vs 实测法） ---------------------------
def d1_probe():
    """D1 静态对照：同一静止位姿下比较
    - 快照法：代码 tp0['offset']（tool_world−root）在参考位姿冻结、世界系刚体复用；
    - 实测法：两指内表面实测中点 mid_surface 反推工具偏置；
    - 代码当前 grip_world/tool_world。
    roll 0 与 π/2 两档，报三者两两差三轴。纯几何诊断，不改控制律/限速/判据。"""
    reset_trial()
    rolls = [("roll_0", 0.0), ("roll_pi2", math.pi / 2.0)]
    settle_frames = int(2.0 / DT)
    sample_frames = 30
    sides = {}
    for tag, roll in rolls:
        arm5 = Q_PRE[:5].copy()
        arm5[4] = roll
        for _ in range(settle_frames):
            flight.ref[:] = ff(HOVER_REF)
            sink.command(arm5, 1.0)
            apply_physics()
        roots, tools, grips, refs, mids, off_tools, off_grips, off_refs, qs = [], [], [], [], [], [], [], [], []
        for _ in range(sample_frames):
            flight.ref[:] = ff(HOVER_REF)
            sink.command(arm5, 1.0)
            apply_physics()
            root = robot.data.root_pos_w.torch[0].cpu().numpy()
            tp = tool_pose()
            mid = surface_midpoint_world()
            if tp["tool_world"] is None or mid is None:
                continue
            roots.append(root * 1000.0)
            tools.append(np.asarray(tp["tool_world"]) * 1000.0)
            grips.append(np.asarray(tp["grip_world"]) * 1000.0)
            refs.append(np.asarray(tp["ref_world"]) * 1000.0)
            mids.append(mid["mid_world"] * 1000.0)
            off_tools.append((np.asarray(tp["tool_world"]) - root) * 1000.0)
            off_grips.append((np.asarray(tp["grip_world"]) - root) * 1000.0)
            off_refs.append((np.asarray(tp["ref_world"]) - root) * 1000.0)
            qs.append(read_state()[4][:5])
        R = np.asarray(roots); T = np.asarray(tools); G = np.asarray(grips)
        RF = np.asarray(refs); M = np.asarray(mids); OT = np.asarray(off_tools)
        OG = np.asarray(off_grips); OR = np.asarray(off_refs)
        sides[tag] = dict(
            roll_rad=round(roll, 6), arm5=arm5.round(5).tolist(),
            root_mean_mm=R.mean(0).round(4).tolist(),
            tool_world_mean_mm=T.mean(0).round(4).tolist(),
            grip_world_mean_mm=G.mean(0).round(4).tolist(),
            ref_world_mean_mm=RF.mean(0).round(4).tolist(),
            mid_surface_mean_mm=M.mean(0).round(4).tolist(),
            offset_tool_world_mean_mm=OT.mean(0).round(4).tolist(),
            offset_grip_world_mean_mm=OG.mean(0).round(4).tolist(),
            offset_ref_world_mean_mm=OR.mean(0).round(4).tolist(),
            ref_minus_mid_mm=(RF.mean(0) - M.mean(0)).round(4).tolist(),
            ref_minus_mid_norm_mm=round(float(np.linalg.norm(RF.mean(0) - M.mean(0))), 4),
            q_arm5_mean_rad=np.asarray(qs).mean(0).round(5).tolist(),
            n=len(roots))
    # 快照冻结参考位姿：复现真实代码 S2 进场 roll=π/2 档
    snap = sides["roll_pi2"]
    snap_off_tool = np.asarray(snap["offset_tool_world_mean_mm"])
    snap_off_grip = np.asarray(snap["offset_grip_world_mean_mm"])
    for tag in rolls:
        tag = tag[0]
        s = sides[tag]
        root = np.asarray(s["root_mean_mm"])
        mid = np.asarray(s["mid_surface_mean_mm"])
        grip = np.asarray(s["grip_world_mean_mm"])
        tool = np.asarray(s["tool_world_mean_mm"])
        snap_tool_pred = root + snap_off_tool
        snap_grip_pred = root + snap_off_grip
        s["snapshot_pred_tool_mm"] = snap_tool_pred.round(4).tolist()
        s["snapshot_pred_grip_mm"] = snap_grip_pred.round(4).tolist()
        s["resid"] = dict(
            snap_grip_minus_mid_mm=(snap_grip_pred - mid).round(4).tolist(),
            grip_minus_mid_mm=(grip - mid).round(4).tolist(),
            snap_grip_minus_grip_mm=(snap_grip_pred - grip).round(4).tolist(),
            snap_tool_minus_mid_mm=(snap_tool_pred - mid).round(4).tolist())
        for k, v in list(s["resid"].items()):
            s["resid"][k.replace("_mm", "_norm_mm")] = round(float(np.linalg.norm(v)), 4)
    r0 = np.asarray(sides["roll_0"]["resid"]["snap_grip_minus_mid_mm"])
    r1 = np.asarray(sides["roll_pi2"]["resid"]["snap_grip_minus_mid_mm"])
    vary = bool(np.linalg.norm(r1 - r0) > 1.0)
    verdict = ("姿态耦合：快照偏置残差随 wrist_roll 档位变化，修法必须任意位姿实测/正解算出，不能补常数"
               if vary else "纯常量错误：两档快照−实测残差为同一常量，可按实测法改正该常量来源")
    sides["snapshot_reference"] = "冻结自 roll=π/2 档（复现真实 S2 进场位姿）"
    # D1 修后验收：新 ref_world（当前位姿实测中点）vs 实测 mid_surface，两档残差 ≤0.5mm。
    rf0 = np.asarray(sides["roll_0"]["ref_minus_mid_mm"])
    rf1 = np.asarray(sides["roll_pi2"]["ref_minus_mid_mm"])
    D1_TOL = 0.5
    d1_pass = bool(np.linalg.norm(rf0) <= D1_TOL and np.linalg.norm(rf1) <= D1_TOL)
    sides["d1_fix_acceptance"] = dict(
        tol_mm=D1_TOL,
        roll0_ref_minus_mid_mm=rf0.round(4).tolist(),
        roll_pi2_ref_minus_mid_mm=rf1.round(4).tolist(),
        roll0_norm_mm=round(float(np.linalg.norm(rf0)), 4),
        roll_pi2_norm_mm=round(float(np.linalg.norm(rf1)), 4),
        passed=d1_pass)
    sides["d1_decision"] = dict(
        roll0_snap_grip_minus_mid_mm=r0.round(4).tolist(),
        roll_pi2_snap_grip_minus_mid_mm=r1.round(4).tolist(),
        roll0_norm_mm=round(float(np.linalg.norm(r0)), 4),
        roll_pi2_norm_mm=round(float(np.linalg.norm(r1)), 4),
        residual_delta_between_levels_mm=(r1 - r0).round(4).tolist(),
        coupled_with_pose=vary, verdict=verdict)
    return dict(probe="d1", sides=sides, verdict=verdict, d1_fix_passed=d1_pass,
                note="快照法=参考位姿冻结的世界系 offset 刚体复用；实测法=当前位姿两指内表面中点反推。修后 ref_world 即实测中点，残差验收 ≤0.5mm。")


# --------------------------- D2 复位探针（写回→捕获→断言→单步） ---------------------------
def d2_reset_probe():
    """D2 验收：复位先把物块写回 authored 柱顶位姿，写回后才捕获 initial_object，
    断言 |z − 柱顶期望| ≤1mm；再单步复核。纯诊断，不改控制律/限速/判据。"""
    rb = reset_trial()
    authored = np.array(PAYLOAD_INIT, dtype=float)
    expected = np.array([PAYLOAD_INIT[0], PAYLOAD_INIT[1], POSTTOP_REST_Z])
    obj_after_reset = payload_pos().copy()
    # ② 写回完成后才捕获 initial_object
    initial_object = obj_after_reset.copy()
    z_err_mm = float(abs(initial_object[2] - expected[2]) * 1000.0)
    xy_err_mm = float(np.linalg.norm(initial_object[:2] - expected[:2]) * 1000.0)
    authored_z_err_mm = float(abs(initial_object[2] - authored[2]) * 1000.0)
    passed = bool(z_err_mm <= 1.0)
    # ③ 单步复核
    sink.command(HOME[:5], 1.0)
    flight.ref[:] = ff(HOVER_REF)
    apply_physics()
    obj_step = payload_pos().copy()
    body_z = float(read_state()[0][2])
    out = dict(
        probe="d2_reset",
        authored_spawn_m=authored.round(5).tolist(),
        expected_rest_m=expected.round(5).tolist(),
        obj_after_reset_m=obj_after_reset.round(5).tolist(),
        initial_object_m=initial_object.round(5).tolist(),
        obj_after_single_step_m=obj_step.round(5).tolist(),
        body_z_after_step_m=round(body_z, 5),
        z_err_vs_rest_mm=round(z_err_mm, 4),
        z_err_vs_authored_mm=round(authored_z_err_mm, 4),
        xy_err_mm=round(xy_err_mm, 4),
        z_tol_mm=1.0,
        assertion_passed=passed,
        reset_readback=rb,
        verdict=("E_RESET_FAIL" if not passed else "reset_ok"))
    log_line(f"[d2] rest={expected.round(4).tolist()} authored={authored.round(4).tolist()} "
             f"obj={obj_after_reset.round(4).tolist()} initial={initial_object.round(4).tolist()} "
             f"z_err_rest={z_err_mm:.3f}mm passed={passed}")
    return out


def y_step_probe():
    """y 阶跃最小实验（静态、不推进）：flight.ref y 各给 +19 / −19 mm 一档，
    量机体 y 是否跟随、稳态误差、收敛时间。不调增益、不改限速。"""
    reset_trial()
    # 悬停稳定
    for _ in range(int(2.0 / DT)):
        flight.ref[:] = HOVER_REF
        sink.command(Q_PRE[:5], 0.95)
        apply_physics()
    base_y = float(read_state()[0][1])
    STEP = 0.019
    HOLD = int(3.0 / DT)
    BAND = 0.002  # 2mm 收敛带

    def _run_step(sign):
        target = HOVER_REF.copy()
        target[1] = base_y + sign * STEP
        trace = []
        settle_frame = None
        for f in range(HOLD):
            sink.command(Q_PRE[:5], 0.95)
            flight.ref[:] = target
            apply_physics()
            pos, eul, lin, ang, q = read_state()
            ey = float(pos[1] - target[1])
            if settle_frame is None and abs(ey) <= BAND:
                # 需连续 10 帧在带内才算收敛
                if all(abs(t["ey_m"]) <= BAND for t in trace[-9:]):
                    settle_frame = f
            trace.append(dict(t=round(f * DT, 4), y=round(float(pos[1]), 6),
                              ey_m=round(ey, 6), vxy=round(float(np.linalg.norm(lin[:2])), 5)))
        tail = trace[-60:]
        steady_err_m = float(np.mean([t["ey_m"] for t in tail]))
        traveled_mm = abs(float(np.mean([t["y"] for t in tail])) - base_y) * 1000.0
        follow = bool(abs(steady_err_m) <= 0.005 and traveled_mm >= 0.7 * STEP * 1000.0)
        return dict(
            sign=("+19" if sign > 0 else "-19"),
            target_y_m=round(float(target[1]), 6),
            baseline_y_m=round(base_y, 6),
            steady_err_mm=round(steady_err_m * 1000.0, 3),
            traveled_mm=round(traveled_mm, 3),
            settle_s=None if settle_frame is None else round(settle_frame * DT, 3),
            follow=follow,
            trace=[(t["t"], t["y"], t["ey_m"], t["vxy"]) for t in trace])

    plus = _run_step(+1)
    # 回中稳定
    for _ in range(int(1.5 / DT)):
        flight.ref[:] = HOVER_REF
        sink.command(Q_PRE[:5], 0.95)
        apply_physics()
    minus = _run_step(-1)

    both_follow = bool(plus["follow"] and minus["follow"])
    verdict = "follow_link_ok" if both_follow else "not_follow_check_layer"
    out = dict(
        probe="y_step", step_mm=19.0, hold_s=3.0, band_mm=2.0,
        baseline_y_m=round(base_y, 6),
        plus=plus, minus=minus,
        conclusion=("跟得上 ⇒ 链路通、只是没接（把 cross 回写即可）" if both_follow
                    else "不跟 ⇒ 权限/限幅/增益挡着，先查清是哪一层，不许直接改增益"),
        verdict=verdict)
    log_line(f"[y-step] +19 err={plus['steady_err_mm']}mm settle={plus['settle_s']}s follow={plus['follow']} "
             f"| -19 err={minus['steady_err_mm']}mm settle={minus['settle_s']}s follow={minus['follow']} "
             f"verdict={verdict}")
    return out


def along_step_probe():
    """沿向只测形态（静态、不推进；硬约束：不改任何增益/限速/前馈）。

    给 ref 沿向(x)一档 20mm 位置阶跃，限速 0.005 m/s ramp 到位后撤销速度指令、
    保持目标；量停稳过冲、稳定时间（连续 N=30 帧在 ±0.5mm 带内）。逐帧记两条
    沿向误差序列：grip−obj（工具相对物块）与 desired−obj（目标相对物块）。
    """
    reset_trial()
    for _ in range(int(2.0 / DT)):
        flight.ref[:] = HOVER_REF
        sink.command(Q_PRE[:5], 0.95)
        apply_physics()
    pos0, _, _, _, _ = read_state()
    base_body_x = float(pos0[0])
    obj0 = payload_pos().copy()
    tool0 = tool_pose()["tool_world"].copy()
    STEP = 0.020
    V_LIM = 0.005  # m/s，沿用既有低速档，不改限速
    BAND = 0.0005  # ±0.5mm 停稳带
    N_SETTLE = 30
    MAX_F = int(6.0 / DT)
    target = HOVER_REF.copy()
    target[0] = base_body_x + STEP
    ref = HOVER_REF.copy()
    ref[0] = base_body_x
    trace = []
    settle_frame = None
    arrived = False
    overshoot_mm = 0.0
    for f in range(MAX_F):
        sink.command(Q_PRE[:5], 0.95)
        # ramp ref.x 到 target，限速 V_LIM；到位后撤销速度指令并保持。
        dx = target[0] - ref[0]
        step_h = V_LIM * DT
        if abs(dx) > step_h:
            ref[0] += np.sign(dx) * step_h
        else:
            ref[0] = target[0]
            if not arrived:
                arrived = True
            flight.ref_velocity[:] = 0.0
        flight.ref[:] = ref
        apply_physics()
        pos, eul, lin, ang, q = read_state()
        obj = payload_pos()
        tp = tool_pose()
        tool = tp["tool_world"]
        grip_obj_x = float((tool[0] - obj[0]) * 1000.0)
        desired_obj_x = float((ref[0] - obj[0]) * 1000.0)
        # 相对各自基线的跟踪偏差：工具实际位移 − 目标位移（抵消固定几何偏置）
        tool_target_x = float(((tool[0] - tool0[0]) - STEP) * 1000.0)
        body_target_x = float((pos[0] - target[0]) * 1000.0)
        if arrived and settle_frame is None and abs(tool_target_x) <= BAND * 1000.0:
            if all(abs(t["tool_target_mm"]) <= BAND * 1000.0 for t in trace[-N_SETTLE + 1:]):
                settle_frame = f
        if arrived:
            overshoot_mm = max(overshoot_mm, tool_target_x)
        trace.append(dict(t=round(f * DT, 4), ref_x=round(float(ref[0]), 6),
                          body_x=round(float(pos[0]), 6),
                          tool_x=round(float(tool[0]), 6), obj_x=round(float(obj[0]), 6),
                          grip_minus_obj_along_mm=round(grip_obj_x, 3),
                          desired_minus_obj_along_mm=round(desired_obj_x, 3),
                          tool_target_mm=round(tool_target_x, 3),
                          body_target_mm=round(body_target_x, 3),
                          vx=round(float(lin[0]), 5), arrived=arrived))
    tail = trace[-N_SETTLE:]
    steady_grip_target_mm = float(np.mean([t["tool_target_mm"] for t in tail]))
    steady_grip_obj_mm = float(np.mean([t["grip_minus_obj_along_mm"] for t in tail]))
    steady_desired_obj_mm = float(np.mean([t["desired_minus_obj_along_mm"] for t in tail]))
    desired_obj_range_mm = round(float(max(t["desired_minus_obj_along_mm"] for t in trace)
                                        - min(t["desired_minus_obj_along_mm"] for t in trace)), 3)
    out = dict(
        probe="along_step", step_mm=20.0, v_limit_mps=V_LIM, band_mm=0.5,
        settle_frames=N_SETTLE, obj0_m=obj0.round(5).tolist(),
        base_body_x_m=round(base_body_x, 6), base_tool_x_m=round(float(tool0[0]), 6),
        target_ref_m=target.round(5).tolist(),
        overshoot_mm=round(overshoot_mm, 3),
        steady_grip_target_mm=round(steady_grip_target_mm, 3),
        steady_grip_minus_obj_mm=round(steady_grip_obj_mm, 3),
        steady_desired_minus_obj_mm=round(steady_desired_obj_mm, 3),
        desired_obj_range_mm=desired_obj_range_mm,
        settle_s=None if settle_frame is None else round(settle_frame * DT, 3),
        trace=[(t["t"], t["grip_minus_obj_along_mm"], t["desired_minus_obj_along_mm"],
                t["tool_target_mm"], t["body_target_mm"], t["vx"]) for t in trace])
    log_line(f"[along-step] overshoot={out['overshoot_mm']}mm steady_grip-target={steady_grip_target_mm:.3f}mm "
             f"settle={out['settle_s']}s desired_obj_range={desired_obj_range_mm}mm")
    return out


def along_scan_probe():
    """v7 阶跃幅度扫描（零参数改动：只测量+算术，增益/限速/前馈一律不动）。

    4 档沿向(x)阶跃 5/10/20/40mm，v_limit 保持 0.005 m/s。起点锚到物块附近：
    tool_x = obj_x − 100mm、tool_y = obj_y、z 悬停高度不变；四档均沿 +x 朝物块，
    40mm 后 tool 距物块仍 60mm，全程无接触。每档 hold ≥20s（40mm 档 25s）。
    停稳带 ±0.5mm、连续 N=30 帧。
    """
    AMPS_MM = [5.0, 10.0, 20.0, 40.0]
    V_LIM = 0.005
    BAND = 0.0005
    N_SETTLE = 30
    ANCHOR_BEHIND_M = 0.100
    HOLD_S = {5.0: 20.0, 10.0: 20.0, 20.0: 20.0, 40.0: 25.0}
    SAMPLE_T = [0.5, 2.0, 5.0, 10.0, 15.0, 20.0]
    results = []

    for amp_mm in AMPS_MM:
        A = amp_mm / 1000.0
        reset_trial()
        # 悬停稳定 2s
        for _ in range(int(2.0 / DT)):
            flight.ref[:] = HOVER_REF
            sink.command(Q_PRE[:5], 0.95)
            apply_physics()
        obj = payload_pos().copy()
        tp0 = tool_pose()
        tool0 = tp0["tool_world"].copy()
        root0 = read_state()[0].copy()
        offset0 = tool0 - root0
        # 锚点：悬停基线 HOVER_REF 静置 2s（与 v6 along_step 探针同一可达条件）。
        # 原定 tool=obj−100mm 的后方锚点在悬停臂型下不可达（root 平移过境残差 182mm），
        # grasp_destination 锚点则落在物块旁（工具−物块 +6.5mm，40mm 档会穿物）；
        # 故锚到可达悬停基线，工具−物块沿向间隙实测记录于 anchor_tool_obj_gap_mm；
        # 四档沿 +x 阶跃，探针为空载开环跟踪形态测量，不接触物块。
        for _ in range(int(2.0 / DT)):
            flight.ref[:] = HOVER_REF
            sink.command(Q_PRE[:5], 0.95)
            apply_physics()
        root_a, _, lin_a, _, _ = read_state()
        tp_a = tool_pose()
        tool_a = tp_a["tool_world"].copy()
        anchor_root_resid_mm = float(np.linalg.norm(root_a - HOVER_REF) * 1000.0)
        anchor_tool_obj_gap_mm = float((tool_a[0] - obj[0]) * 1000.0)
        anchor_reached = anchor_root_resid_mm <= 5.0
        root_target = root_a.copy()
        root_target[0] += A
        target = root_target.copy()
        ref = root_a.copy()
        hold_s = HOLD_S[amp_mm]
        max_f = int(hold_s / DT)
        trace = []
        settle_frame = None
        arrived = False
        f0 = None
        for f in range(max_f):
            sink.command(Q_PRE[:5], 0.95)
            dx = target[0] - ref[0]
            step_h = V_LIM * DT
            if abs(dx) > step_h:
                ref[0] += np.sign(dx) * step_h
            else:
                ref[0] = target[0]
                if not arrived:
                    arrived = True
                    f0 = f
                flight.ref_velocity[:] = 0.0
            flight.ref[:] = ref
            apply_physics()
            pos, eul, lin, ang, q = read_state()
            objf = payload_pos()
            tpf = tool_pose()
            tool = tpf["tool_world"]
            tool_target = float(((tool[0] - tool_a[0]) - A) * 1000.0)
            grip_obj = float((tool[0] - objf[0]) * 1000.0)
            desired_obj = float((ref[0] - objf[0]) * 1000.0)
            trace.append(dict(t=round(f * DT, 4), ref_x=round(float(ref[0]), 6),
                              body_x=round(float(pos[0]), 6), tool_x=round(float(tool[0]), 6),
                              obj_x=round(float(objf[0]), 6),
                              grip_minus_obj_mm=round(grip_obj, 3),
                              desired_minus_obj_mm=round(desired_obj, 3),
                              tool_target_mm=round(tool_target, 3),
                              vx_body_mmps=round(float(lin[0]) * 1000.0, 4), arrived=arrived))
            if arrived and settle_frame is None and abs(tool_target) <= BAND * 1000.0:
                if all(abs(t["tool_target_mm"]) <= BAND * 1000.0 for t in trace[-N_SETTLE + 1:]):
                    settle_frame = f

        # v0：进入后 0.5s（f0 起 30 帧）tool x 平均速度 mm/s
        f1 = min(f0 + int(0.5 / DT), len(trace) - 1)
        v0_tool_mmps = (trace[f1]["tool_x"] - trace[f0]["tool_x"]) / (0.5) * 1000.0
        v0_body_mmps = float(np.mean([t["vx_body_mmps"] for t in trace[f0:f1 + 1]]))
        ratio = v0_tool_mmps / amp_mm  # s^-1
        tail = trace[-int(1.0 / DT):]
        steady_resid_mm = float(np.mean([t["tool_target_mm"] for t in tail]))
        end_vx_mmps = float(np.mean([t["vx_body_mmps"] for t in tail]))
        samples = {}
        for st in SAMPLE_T:
            if st <= hold_s:
                idx = min(range(len(trace)), key=lambda i: abs(trace[i]["t"] - st))
                samples[f"{st}s"] = dict(t=trace[idx]["t"],
                                         tool_target_mm=trace[idx]["tool_target_mm"],
                                         vx_body_mmps=trace[idx]["vx_body_mmps"],
                                         ref_x=trace[idx]["ref_x"])
        results.append(dict(
            amp_mm=amp_mm, hold_s=hold_s, v_limit_mps=V_LIM, band_mm=0.5,
            settle_frames=N_SETTLE,
            anchor=dict(hover_ref_m=HOVER_REF.copy(),
                        tool_after_anchor_m=tool_a.round(5).tolist(),
                        anchor_root_resid_mm=round(anchor_root_resid_mm, 3),
                        anchor_tool_obj_gap_mm=round(anchor_tool_obj_gap_mm, 3),
                        anchor_reached=bool(anchor_reached),
                        obj_m=obj.round(5).tolist()),
            v0_tool_mmps=round(v0_tool_mmps, 3), v0_body_mmps=round(v0_body_mmps, 3),
            v0_frame_range=[f0, f1], v0_window_s=0.5, v0_basis="tool_world x 位移/0.5s",
            v0_over_amp_s_inv=round(ratio, 5),
            steady_residual_mm=round(steady_resid_mm, 3),
            settle_s=None if settle_frame is None else round(settle_frame * DT, 3),
            end_vx_mmps=round(end_vx_mmps, 4),
            samples=samples,
            trace=[(t["t"], t["grip_minus_obj_mm"], t["desired_minus_obj_mm"],
                    t["tool_target_mm"], t["vx_body_mmps"], t["ref_x"]) for t in trace]))
        log_line(f"[along-scan] A={amp_mm}mm v0={v0_tool_mmps:.2f}mm/s ratio={ratio:.4f}s^-1 "
                 f"steady={steady_resid_mm:.3f}mm settle={results[-1]['settle_s']}s end_vx={end_vx_mmps:.3f}")

    ratios = [r["v0_over_amp_s_inv"] for r in results]
    kp_fit = float(np.mean(ratios))
    kp_spread = float(np.std(ratios, ddof=1)) if len(ratios) > 1 else 0.0
    out = dict(probe="along_scan", v_limit_mps=V_LIM, band_mm=0.5, settle_frames=N_SETTLE,
               anchor_rule="锚到可达悬停基线 HOVER_REF 静置2s；原定 tool=obj−100mm 后方锚点在悬停臂型下不可达（root 过境残差182mm），grasp_destination 锚点落在物块旁会穿物；工具−物块沿向间隙实测记于 anchor_tool_obj_gap_mm；空载开环跟踪形态测量，不接触物块",
               amps=results, kp_fit_s_inv=round(kp_fit, 5), kp_std_s_inv=round(kp_spread, 5),
               ratios_s_inv=[round(x, 5) for x in ratios])
    return out


# --------------------------- contact acceptance ---------------------------
def verify_contact():
    """静态抓取验收：飞到抓取点、臂到 q_pre、g 1.0→0 闭合，读双侧法向力与 τc。

    验收：双侧法向力 >0.01 N 且非 0，|τc|≤0.05 N·m。力拿不到则 S4 不可判定。
    """
    reset_trial()
    # 臂预置 q_pre、夹爪半开，先在悬停位稳定
    for _ in range(int(3.0 / DT)):
        flight.ref[:] = HOVER_REF
        sink.command(Q_PRE[:5], 0.95)
        apply_physics()
    # 复刻 grasp_1p7 L139-147：用固定指内表面锚点求机体目的地（而非机体原点对物）
    anchor_local = None
    try:
        metro = FingerMetrology(sim.stage, "/World/envs/env_0/Follower")
        hits = metro.intersections(metro.geometry["gripper"], GRIP_DEPTH)
        inner = float(hits.max())
        anchor_local = np.array([inner + PAYLOAD_SIZE / 2 + .005, 0., -GRIP_DEPTH])
        pf = robot.data.body_pos_w.torch[0, FIXED_BODY].cpu().numpy()
        rf = rotation(robot.data.body_quat_w.torch[0, FIXED_BODY].cpu().numpy())
        root = robot.data.root_pos_w.torch[0].cpu().numpy()
        obj0 = payload_pos()
        offset = pf + rf @ anchor_local - root
        destination = obj0 - offset
        destination[2] += PLANE_Z_CORR  # 改动 3：闭合平面高度补偿
    except Exception as e:  # noqa: BLE001
        destination = GRASP_TARGET.copy()
        anchor_local = None
        diag_metro_error = repr(e)
    else:
        diag_metro_error = None
    # 飞到锚点补偿后的目的地
    for _ in range(int(8.0 / DT)):
        flight.ref[:] = destination
        sink.command(Q_PRE[:5], 0.95)
        apply_physics()
        if np.linalg.norm(read_state()[0] - destination) < 0.02:
            break
    g = 0.95
    trace = []
    for f in range(int(4.0 / DT)):
        g = max(0.0, g - GRIP_SLEW)
        sink.command(Q_PRE[:5], g)
        apply_physics()
        fn_f, fn_m = contact_forces()
        tau = contact_torque()
        trace.append(dict(g=round(g, 4), fn_f=round(fn_f, 5), fn_m=round(fn_m, 5),
                          tau=round(tau, 5)))
    fn_f = [r["fn_f"] for r in trace]
    fn_m = [r["fn_m"] for r in trace]
    taus = [r["tau"] for r in trace]
    fn_min_series = [min(a, b) for a, b in zip(fn_f, fn_m)]
    contact_ok = bool(max(fn_min_series) > 0.01 and max(fn_f) > 0.0 and max(fn_m) > 0.0
                      and max(taus) <= 0.05)

    # 诊断：手指/物世界位姿、距离、传感器矩阵形状与非零
    diag = {}
    try:
        obj = payload_pos()
        if FIXED_BODY is not None:
            pf = robot.data.body_pos_w.torch[0, FIXED_BODY].cpu().numpy()
            pm = robot.data.body_pos_w.torch[0, MOVING_BODY].cpu().numpy()
            diag["fixed_pos"] = pf.round(5).tolist()
            diag["moving_pos"] = pm.round(5).tolist()
            diag["payload_pos"] = obj.round(5).tolist()
            diag["dist_fixed_payload"] = round(float(np.linalg.norm(pf - obj)), 5)
            diag["dist_moving_payload"] = round(float(np.linalg.norm(pm - obj)), 5)
        diag["anchor_local"] = anchor_local.round(5).tolist() if anchor_local is not None else None
        diag["destination"] = destination.round(5).tolist()
        diag["metro_error"] = diag_metro_error
        # 重叠探针：按当前手指偏移把机体平移到手指压向物，看传感器是否出力
        if FIXED_BODY is not None:
            pr = robot.data.root_pos_w.torch[0].cpu().numpy()
            pf = robot.data.body_pos_w.torch[0, FIXED_BODY].cpu().numpy()
            probe_target = obj - (pf - pr)
            probe_fmax, probe_min_dist = 0.0, 1e9
            for _ in range(150):
                flight.ref[:] = probe_target
                sink.command(Q_PRE[:5], 0.0)
                apply_physics()
                f_f, f_m = contact_forces()
                probe_fmax = max(probe_fmax, f_f, f_m)
                pf2 = robot.data.body_pos_w.torch[0, FIXED_BODY].cpu().numpy()
                probe_min_dist = min(probe_min_dist, float(np.linalg.norm(pf2 - obj)))
            diag["probe_target"] = probe_target.round(5).tolist()
            diag["probe_fmax_N"] = round(probe_fmax, 5)
            diag["probe_min_dist_m"] = round(probe_min_dist, 5)
        for nm, s in (("fixed", sensor_f), ("moving", sensor_m)):
            m = s.data.normal_force_matrix_w.torch
            diag[f"{nm}_matrix_shape"] = list(m.shape)
            diag[f"{nm}_matrix_nonzero"] = int((m != 0).sum().item())
        diag["root_pos_after_probe"] = robot.data.root_pos_w.torch[0].cpu().numpy().round(5).tolist()
        diag["payload_after_probe"] = payload_pos().round(5).tolist()
        # 枚举 Follower 下含 gripper/jaw 的 prim 与 ContactReportAPI 挂载情况
        from pxr import Usd, UsdPhysics, PhysxSchema
        fprim = sim.stage.GetPrimAtPath("/World/envs/env_0/Follower")
        hits = []
        for prim in Usd.PrimRange(fprim, Usd.TraverseInstanceProxies()):
            p = str(prim.GetPath())
            if "gripper" in p.lower() or "jaw" in p.lower():
                hits.append(dict(path=p,
                                 body=prim.HasAPI(UsdPhysics.RigidBodyAPI),
                                 collision=prim.HasAPI(UsdPhysics.CollisionAPI),
                                 report_api=prim.HasAPI(PhysxSchema.PhysxContactReportAPI)))
        diag["finger_prims"] = hits
    except Exception as e:  # noqa: BLE001
        diag["error"] = repr(e)

    return dict(
        contact_ok=contact_ok,
        fn_f_max=round(max(fn_f), 5), fn_m_max=round(max(fn_m), 5),
        fn_f_median=round(float(np.median(fn_f)), 5),
        fn_m_median=round(float(np.median(fn_m)), 5),
        fn_min_max=round(max(fn_min_series), 5),
        tau_c_max=round(max(taus), 5),
        body_names=BODY_NAMES, diag=diag,
        trace=[(r["g"], r["fn_f"], r["fn_m"], r["tau"]) for r in trace])


def verify_grasp_static():
    """Run-4 静态抓取验收：S2 闭环插入 -> S3 就位 -> S4 柔顺闭合 -> 抬升 120mm 持物。

    四项闸：双侧法向力都 >0.01N；|τc|≤0.05N·m；物块位移 ≤2mm；抬升后持物不掉。
    预算双口径：主判定冻结 S2=20.0s；并列 production 预算 S2=300.0s（18000 帧），
    两个残差都报；主判定不改成 300s。
    """
    def _pre_transit():
        reset_trial()
        for _ in range(int(3.0 / DT)):
            flight.ref[:] = ff(HOVER_REF)
            sink.command(Q_PRE[:5], 0.95)
            apply_physics()
        transit(ff([0.0, 0.0, 1.45]).tolist(), 2.0, arm5=Q_PRE[:5], g=0.95)
        transit(ff(S1_PRE).tolist(), 6.0, arm5=Q_PRE[:5], g=0.95)

    rows = []
    _pre_transit()
    s2_res, s2_abort = run_s2_insert(PAYLOAD_INIT.copy(), rows, timeout_s=TIMEOUT["S2"])

    # production 预算并列复测：主判定 20s 不过时，复位后用 300s 再跑一次 S2。
    s2_ext = None
    if not s2_res["exit_criteria_met"]:
        rows_ext = []
        _pre_transit()
        s2_ext, _ = run_s2_insert(PAYLOAD_INIT.copy(), rows_ext, timeout_s=300.0)
    passed_s2 = s2_res["exit_criteria_met"] or (s2_ext is not None and s2_ext["exit_criteria_met"])

    s3_res = s3_abort = None
    if passed_s2:
        s3_res, s3_abort = run_phase("S3", grasp_destination(), Q_PRE[:5], 0.95,
                                     gate_s3, PAYLOAD_INIT.copy(), phase_rows=rows)
    s4_res = s4_abort = None
    if passed_s2 and (s3_res is None or s3_res["exit_criteria_met"]):
        s4_res, s4_abort = run_s4_close(PAYLOAD_INIT.copy(), rows)

    initial_z = PAYLOAD_INIT[2]
    lift = dict(lift_mm=0.0, slip_mm=None, contact_pct=0.0, hold_follow=False)
    if s4_res is not None and s4_res["exit_criteria_met"]:
        lift_start = flight.ref.copy()
        for i in range(240):
            u = min(1.0, i / 240.0)
            u = u * u * (3 - 2 * u)
            flight.ref[:] = lift_start + np.array([0.0, 0.0, 0.12 * u])
            sink.command(Q_PRE[:5], 0.0)
            apply_physics()
        hold_obj, hold_forces = [], []
        for _ in range(180):
            sink.command(Q_PRE[:5], 0.0)
            apply_physics()
            hold_obj.append(payload_pos())
            hold_forces.append(contact_forces())
        hold_obj = np.asarray(hold_obj)
        hf = np.asarray(hold_forces)
        lift["lift_mm"] = round(float((hold_obj[:, 2].min() - initial_z) * 1000), 3)
        lift["slip_mm"] = round(float(max(0.0, hold_obj[0, 2] - hold_obj[-1, 2]) * 1000), 3)
        lift["contact_pct"] = round(float(np.all(hf > 0.01, axis=1).mean()) * 100.0, 2)
        lift["hold_follow"] = bool(lift["lift_mm"] >= 80 and lift["slip_mm"] < 5.0
                                   and lift["contact_pct"] > 95.0)

    fn_f_peak = max((r["fn"][0] for r in rows), default=0.0)
    fn_m_peak = max((r["fn"][1] for r in rows), default=0.0)
    tau_max = max((r["tau"] for r in rows), default=0.0)
    obj_disp_max = max((float(np.linalg.norm(np.array(r["obj"]) - PAYLOAD_INIT))
                        for r in rows), default=0.0)
    bilateral = bool(min(fn_f_peak, fn_m_peak) > 0.01)
    tau_ok = bool(tau_max <= 0.05)
    disp_ok = bool(obj_disp_max <= 0.002)
    hold_ok = bool(lift["hold_follow"])
    primary_s2_ok = bool(s2_res["exit_criteria_met"])
    ext_s2_ok = bool(s2_ext is not None and s2_ext["exit_criteria_met"])
    contact_ok = bool(bilateral and tau_ok and disp_ok and hold_ok
                       and primary_s2_ok
                       and (s4_res is not None and s4_res["exit_criteria_met"]))

    # 末帧间隙诊断
    tp = tool_pose()
    gap_diag = None
    if tp["surfaces"] is not None and tp["obj_rel_x"] is not None:
        gap_diag = dict(gap_fixed_mm=round((tp["obj_rel_x"] - tp["surfaces"][0]) * 1000, 3),
                        gap_moving_mm=round((tp["surfaces"][1] - tp["obj_rel_x"]) * 1000, 3),
                        obj_rel_x_mm=round(tp["obj_rel_x"] * 1000, 3))

    return dict(
        static_ok=contact_ok,
        budget=dict(s2_primary_s=TIMEOUT["S2"], s2_production_s=300.0,
                    primary_s2_ok=primary_s2_ok, production_s2_ok=ext_s2_ok,
                    note="主判定冻结 20.0s；300.0s（18000 帧）仅作能力上限并列，主判定未放宽"),
        gates=dict(bilateral_force=bilateral, tau_ok=tau_ok,
                   obj_disp_ok=disp_ok, lift_hold=hold_ok),
        fn_f_peak_N=round(float(fn_f_peak), 5),
        fn_m_peak_N=round(float(fn_m_peak), 5),
        tau_c_max_Nm=round(float(tau_max), 5),
        obj_disp_max_mm=round(float(obj_disp_max * 1000), 3),
        gap_final=gap_diag,
        s2=s2_res, s2_production=s2_ext, s3=s3_res, s4=s4_res, lift=lift,
        n_frames=len(rows),
        last_rows=rows[-12:], first_rows=rows[:3],
        trace=[(r["t"], r["fn"][0], r["fn"][1], r["tau"], r["obj"][2]) for r in rows])


# --------------------------- baseline teleop ---------------------------
def baseline_teleop_once():
    """脚本化遥操替身 v3：五阶段串完整（飞行+臂+夹爪+对准迭代+抬升/横移/下降释放），同限速。

    setpoint 按类人离散节奏 10 Hz 更新（每 6 帧一次），其余帧保持；含 S2 横向对准迭代；
    臂 0.02 rad/帧、夹爪 0.02 g/帧；限速 0.30/0.25 m/s。脚本化替身，非真人。
    """
    from manual_flight import ManualFlightInput
    manual = ManualFlightInput(home_xy=(0.0, 0.0), z_home=HOVER_Z,
                               max_speed=MAX_HV, max_vspeed=MAX_VV,
                               xy_limit=2.50, z_min=0.50, z_max=1.80)
    reset_trial()
    manual.sync(robot.data.root_pos_w.torch[0].cpu().numpy().copy())
    seg_times = {}
    ALIGN_HZ = 10
    ALIGN_FRAME = max(1, int(round(1.0 / ALIGN_HZ / DT)))

    def fly_to(wp, budget_s, arm5, g):
        t0 = time.monotonic()
        for _ in range(int(budget_s / DT)):
            flight.ref[:] = manual.update(DT, position=read_state()[0])
            sink.command(arm5, g)
            apply_physics()
            if np.linalg.norm(read_state()[0] - np.asarray(wp)) < 0.02:
                break
        return round(time.monotonic() - t0, 3)

    t0 = time.monotonic()
    seg_times["S0_hover"] = fly_to(HOVER_REF, 2.0, HOME[:5], 1.0)
    seg_times["S1_cruise"] = fly_to(CRUISE_REF, 6.0, Q_PRE[:5], 0.95)
    seg_times["S2_descend"] = fly_to(GRASP_TARGET, 6.0, Q_PRE[:5], 0.95)
    # S2 对准迭代：10 Hz 离散更新，横/沿对到锚点目的地 5mm 内（与自主侧同对准律的人工节奏版）
    t2a = time.monotonic()
    align_dest = grasp_destination()
    for f in range(int(3.0 / DT)):
        if f % ALIGN_FRAME == 0:
            flight.ref[:] = manual.update(DT, position=read_state()[0])
            err = align_dest - read_state()[0]
            if np.linalg.norm(err[:2]) > 0.005:
                flight.ref[:] = slew_ref(flight.ref.copy(), align_dest, DT, 0.08, 0.08)
        sink.command(Q_PRE[:5], 0.95)
        apply_physics()
        if np.linalg.norm(read_state()[0][:2] - align_dest[:2]) < 0.005:
            break
    seg_times["S2_align_iter"] = round(time.monotonic() - t2a, 3)
    # S3 臂到位保持
    t3 = time.monotonic()
    for _ in range(int(1.0 / DT)):
        sink.command(Q_PRE[:5], 0.95)
        flight.ref[:] = align_dest
        apply_physics()
    seg_times["S3_arm_settle"] = round(time.monotonic() - t3, 3)
    # S4 闭爪 g 0.95→0
    t4 = time.monotonic()
    g = 0.95
    for _ in range(int(3.0 / DT)):
        g = max(0.0, g - GRIP_SLEW)
        sink.command(Q_PRE[:5], g)
        flight.ref[:] = align_dest
        apply_physics()
    seg_times["S4_grip_close"] = round(time.monotonic() - t4, 3)
    # S5 抬升 -> 横移 Post2 上方 -> 下降 -> 释放开爪 -> 后撤
    seg_times["S5_lift"] = fly_to(CRUISE_REF, 3.0, Q_PRE[:5], 0.0)
    seg_times["S5_cruise_post2"] = fly_to(np.array([0.6, 2.0, HOVER_Z]), 6.0, Q_PRE[:5], 0.0)
    seg_times["S5_descend"] = fly_to(POST2, 4.0, Q_PRE[:5], 0.0)
    t5 = time.monotonic()
    g = 0.0
    for _ in range(int(2.0 / DT)):
        g = min(1.0, g + GRIP_SLEW)
        sink.command(Q_PRE[:5], g)
        flight.ref[:] = POST2
        apply_physics()
    seg_times["S5_release"] = round(time.monotonic() - t5, 3)
    total = round(time.monotonic() - t0, 3)
    return total, seg_times


def main():
    t_start = time.monotonic()
    log_line(f"[auto_skill_v18] out={OUT} smoke={ARGS_CLI.smoke} trials={ARGS_CLI.trials}")

    # Run-4 离线标定：C1 锚点偏置 + C2 位置环稳态偏置；已有标定证据则复用，不重复跑。
    calib_path = OUT / "calibration_v18.json"
    if calib_path.exists():
        _cd = json.loads(calib_path.read_text(encoding="utf-8"))
        CALIB["c1"] = _cd["c1"]
        CALIB["c2"] = _cd["c2"]
        CALIB["b_pos"] = np.asarray(_cd["b_pos"], dtype=np.float64)
        CALIB["b_anchor"] = np.asarray(_cd["b_anchor"], dtype=np.float64)
        CALIB["notes"] = _cd.get("notes", [])
        log_line("[calib] 复用既有 calibration_v18.json；"
                 f"c2 choice={CALIB['c2']['choice']} b_pos_mm={CALIB['c2']['b_pos_mean_mm']}")
    else:
        calibrate()
        log_line(f"[calib] c2 b_pos_mm={CALIB['c2']['b_pos_mean_mm']} choice={CALIB['c2']['choice']}")
        log_line(f"[calib] c1 along={CALIB['c1']['b_along_mm']}mm std={CALIB['c1']['b_along_std_mm']}mm "
                 f"cross={CALIB['c1']['b_cross_mm']}mm depth={CALIB['c1']['b_depth_mm']}mm "
                 f"constant={CALIB['c1']['anchor_constant_bias']}")
        calib_path.write_text(jdump(
            {"c1": CALIB["c1"], "c2": CALIB["c2"],
             "b_pos": CALIB["b_pos"].round(6).tolist(),
             "b_anchor": CALIB["b_anchor"].round(6).tolist(),
             "notes": CALIB["notes"]}, indent=2), encoding="utf-8")

    if ARGS_CLI.calibrate_only:
        log_line("[calibrate-only] 标定完成，退出。")
        app.close()
        return

    if ARGS_CLI.metrology_probe:
        probe = metrology_probe()
        (OUT / f"metrology_probe_{TAG}.json").write_text(jdump(probe, indent=2), encoding="utf-8")
        log_line(f"[probe] keys={probe['metro_geometry_keys']} key_match={probe['key_match']} "
                 f"inner_inv_mm={probe['translation_invariant_fixed_inner_x_mm']} "
                 f"open_width_mm={probe['runtime_open_width_mm_g1']}")
        app.close()
        return

    if ARGS_CLI.h1_probe:
        h1 = h1_probe()
        (OUT / f"h1_probe_{TAG}.json").write_text(jdump(h1, indent=2), encoding="utf-8")
        log_line(f"[h1] verdict={h1['verdict']} diff_mm={h1['sides']['roll_pi2_minus_roll_0']['rel_diff_mm']} "
                 f"systematic={h1['sides']['roll_pi2_minus_roll_0']['any_axis_systematic']}")
        app.close()
        return

    if ARGS_CLI.d1_probe:
        d1 = d1_probe()
        (OUT / f"d1_probe_{TAG}.json").write_text(jdump(d1, indent=2), encoding="utf-8")
        log_line(f"[d1] coupled={d1['sides']['d1_decision']['coupled_with_pose']} "
                 f"roll0={d1['sides']['d1_decision']['roll0_snap_grip_minus_mid_mm']} "
                 f"rollpi2={d1['sides']['d1_decision']['roll_pi2_snap_grip_minus_mid_mm']}")
        app.close()
        return

    if ARGS_CLI.d2_reset_probe:
        d2 = d2_reset_probe()
        (OUT / f"d2_reset_{TAG}.json").write_text(jdump(d2, indent=2), encoding="utf-8")
        app.close()
        return

    if ARGS_CLI.y_step_probe:
        ys = y_step_probe()
        (OUT / f"y_step_{TAG}.json").write_text(jdump(ys, indent=2), encoding="utf-8")
        app.close()
        return

    if ARGS_CLI.along_step_probe:
        al = along_step_probe()
        (OUT / f"along_step_{TAG}.json").write_text(jdump(al, indent=2), encoding="utf-8")
        app.close()
        return

    if ARGS_CLI.along_scan_probe:
        sc = along_scan_probe()
        (OUT / f"along_scan_{TAG}.json").write_text(jdump(sc, indent=2), encoding="utf-8")
        app.close()
        return

    gap_arm = verify_arm_tracking()
    gap_cruise = verify_cruise_steady()
    log_line(f"[gap-a] arm steady_max_err={gap_arm['steady_max_err_rad']} rad "
             f"settle={gap_arm['settle_s']}s")
    log_line(f"[gap-b] cruise steady_err={gap_cruise['steady_err_m']} m "
             f"steady_vxy={gap_cruise['steady_vxy']} m/s")
    (OUT / f"gap_verification_{TAG}.json").write_text(
        jdump({"arm": gap_arm, "cruise": gap_cruise}, indent=2), encoding="utf-8")

    # Run-5：夹爪几何量测量 + S2 比例环 4mm→收敛验收。
    geometry = measure_grasp_geometry()
    ring = verify_s2_ring()
    geom_out = dict(geometry=geometry, s2_ring=ring,
                    grip_center_depth_m=GRIP_DEPTH,
                    segment_speeds=dict(far=S2_V_FAR, near=S2_V_NEAR, touch=S2_V_TOUCH))
    (OUT / f"grasp_geometry_{TAG}.json").write_text(jdump(geom_out, indent=2), encoding="utf-8")
    log_line(f"[geometry] open_width={geometry.get('open_width_mm')}mm "
             f"z_delta={geometry.get('plane_z_delta_vs_object_mm')}mm "
             f"depth={geometry.get('tool_to_plane_depth_mm')}mm")
    log_line(f"[s2-ring] direct-ref seg=[{S2_V_FAR},{S2_V_NEAR},{S2_V_TOUCH}] "
             f"settle={ring['settle_s']}s "
             f"cross={ring['final_cross_mm']}mm along={ring['final_along_mm']}mm")

    contact = verify_grasp_static()
    contact["geometry"] = geometry
    contact["s2_ring"] = ring
    log_line(f"[static-grasp] ok={contact['static_ok']} gates={contact['gates']} "
             f"fn_f={contact['fn_f_peak_N']} fn_m={contact['fn_m_peak_N']} "
             f"tau={contact['tau_c_max_Nm']} disp={contact['obj_disp_max_mm']}mm "
             f"lift={contact['lift']}")
    (OUT / f"contact_check_{TAG}.json").write_text(jdump(contact, indent=2), encoding="utf-8")

    # 静态验收不过：不跑 12 集（指令 §三），落空汇总后退出。
    if not contact["static_ok"] and not ARGS_CLI.smoke:
        log_line("[static-grasp] 未过静态验收，按指令不进入 12 集正式试验。")
        summary = dict(smoke=False, tag=TAG, static_blocked=True,
                       static=contact, k12=0, rate=0.0, k10=0,
                       unsafe_15deg_events=0, att_gate_1p2_exceeded_count=0,
                       fail_distribution={}, trials=[],
                       gap_arm=dict(steady_max_err_rad=gap_arm["steady_max_err_rad"],
                                    settle_s=gap_arm["settle_s"]),
                       gap_cruise=dict(steady_err_m=gap_cruise["steady_err_m"],
                                       steady_vxy=gap_cruise["steady_vxy"]),
                       geometry=geometry, s2_ring=ring,
                       human_inputs_per_trial=0, human_dofs=9)
        (OUT / f"summary_{TAG}.json").write_text(jdump(summary, indent=2), encoding="utf-8")
        app.close()
        return

    trials = []
    phase_rows_all = []

    if ARGS_CLI.baseline_teleop:
        runs = [baseline_teleop_once() for _ in range(3)]
        totals = [r[0] for r in runs]
        seg_agg = {}
        for _, seg in runs:
            for k, v in seg.items():
                seg_agg.setdefault(k, []).append(v)
        seg_median = {k: round(float(np.median(v)), 3) for k, v in seg_agg.items()}
        t_h = float(np.median(totals))
        baseline = dict(
            T_h_replay=t_h, T_h_runs=totals, segment_median_s=seg_median,
            segment_runs=[seg for _, seg in runs],
            model_estimate=21.10, delta_vs_model=round(t_h - 21.10, 3),
            real_segments="飞行段为 sim 内位置闭环实测；臂/夹爪段为按 0.02 rad/帧、0.02 g/帧速率的脚本化推进，未含真实接触力反馈",
            note="脚本化遥操替身，非真人；xy_limit 由出厂 0.80 抬到 2.50 覆盖 y=2.0，"
                 "出厂包络下人工不可达；限速 0.30/0.25 m/s，臂 0.02 rad/帧，夹爪 0.02 g/帧",
            envelope="xy_limit=2.50, z=[0.50,1.80]（出厂 0.80/[0.80,1.80] 够不到 y=2.0）")
        (OUT / "baseline_teleop_v18.json").write_text(
            jdump(baseline, indent=2), encoding="utf-8")
        log_line(f"[baseline] T_h={t_h}s runs={totals}")
        app.close()
        return

    n_trials = 1 if ARGS_CLI.smoke else ARGS_CLI.trials
    trial_records = []
    global REC
    REC = PresenceRecorder(OUT / "payload_track_v18block.jsonl")
    INJECT_SLIP["armed"] = True
    for k in range(n_trials):
        tid = f"ep_{9601 + k}" if not ARGS_CLI.smoke else "smoke"
        rows = []
        log_line(f"[trial] {tid} start")
        rec = run_trial(tid, rows)
        trial_records.append(rec)
        phase_rows_all.extend([dict(trial=tid, **r) for r in rows])
        with open(OUT / f"trials_{TAG}.jsonl", "a", encoding="utf-8") as f:
            f.write(jdump(rec) + "\n")
        with open(OUT / f"phase_{TAG}.jsonl", "a", encoding="utf-8") as f:
            for r in rows:
                f.write(jdump(dict(trial=tid, **r)) + "\n")
        log_line(f"[trial] {tid} success={rec['success']} reached={rec['reached']} "
                 f"fail={rec['fail_code']} unsafe15={rec['unsafe_15deg']} "
                 f"att1.2={rec['att_gate_1p2_exceeded']} T_auto={rec['T_auto']}")

    # 汇总
    successes = [r for r in trial_records if r["success"]]
    unsafe15 = [r for r in trial_records if r["unsafe_15deg"]]
    att12 = [r for r in trial_records if r["att_gate_1p2_exceeded"]]
    fail_dist = {}
    for r in trial_records:
        if not r["success"]:
            code = r["fail_code"] or "E_OTHER"
            # E_RESET_FAIL / E_NO_CONTACT 为诊断标签，门统计映射 E_OTHER；原始标签保留在 trials 记录里。
            if code in ("E_RESET_FAIL", "E_NO_CONTACT"):
                code = "E_OTHER"
            fail_dist[code] = fail_dist.get(code, 0) + 1
    T_autos = [r["T_auto"] for r in trial_records]
    T_walls = [r["T_auto_wall"] for r in trial_records]
    t_auto_med = float(np.median(T_autos)) if T_autos else None

    summary = dict(
        smoke=bool(ARGS_CLI.smoke), tag=TAG,
        k12=len(successes), rate=round(len(successes) / max(1, len(trial_records)), 4),
        k10=sum(1 for r in trial_records[:10] if r["success"]),
        unsafe_15deg_events=len(unsafe15),
        att_gate_1p2_exceeded_count=len(att12),
        fail_distribution=fail_dist,
        contact_acceptance=contact,
        geometry=geometry, s2_ring=ring,
        T_auto_control_per_trial=T_autos,
        T_auto_control_median=t_auto_med,
        T_auto_control_min=round(float(np.min(T_autos)), 3) if T_autos else None,
        T_auto_control_max=round(float(np.max(T_autos)), 3) if T_autos else None,
        T_auto_wall_per_trial=T_walls,
        T_auto_wall_total=round(time.monotonic() - t_start, 3),
        gap_arm=dict(steady_max_err_rad=gap_arm["steady_max_err_rad"],
                     settle_s=gap_arm["settle_s"]),
        gap_cruise=dict(steady_err_m=gap_cruise["steady_err_m"],
                        steady_vxy=gap_cruise["steady_vxy"]),
        human_inputs_per_trial=0, human_dofs=9,
        trials=[dict(trial_id=r["trial_id"], success=r["success"], reached=r["reached"],
                     fail_code=r["fail_code"], unsafe_15deg=r["unsafe_15deg"],
                     att_gate_1p2_exceeded=r["att_gate_1p2_exceeded"],
                     T_auto=r["T_auto"], T_auto_wall=r["T_auto_wall"],
                     reset_readback=r.get("reset_readback"), retries=r["retries"])
                for r in trial_records])
    (OUT / f"summary_{TAG}.json").write_text(jdump(summary, indent=2),
                                      encoding="utf-8")
    log_line(f"[summary] k12={len(successes)}/{len(trial_records)} unsafe15={len(unsafe15)} "
             f"att1.2={len(att12)} T_auto_med={t_auto_med}")
    audit = analyze_presence(REC.records, trial_records)
    REC.close()
    (OUT / "presence_audit_v18block.json").write_text(jdump(audit, indent=2),
                                                     encoding="utf-8")
    log_line(f"[presence] frames={audit['n_frames']} branch={audit.get('branch')} "
             f"t_slip={'yes' if audit.get('t_slip') else 'none'}")
    app.close()


if __name__ == "__main__":
    main()
