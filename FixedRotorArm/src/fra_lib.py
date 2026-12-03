"""Fixed-rotor aerial manipulator (FRA) MuJoCo prototype.

Seven control inputs:
  * four fixed-direction rotor thrusts (body +z, N)
  * three arm joint torques (Nm)

The model keeps a free 6-DOF base, arm-body inertial coupling, first-order
rotor thrust dynamics, joint torque/velocity checks, contact forces, and
separate task/safety/flight/saturation metrics.
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parents[1]
XML = HERE / "models" / "fra_model.xml"

DT = 0.0025
POS_TOL = 0.020
AXIS_TOL_DEG = 5.0
WALL_CLEAR_MIN = 0.005
BASE_Y_MAX = 0.30
THRUST_MAX = 20.0
TAU_MAX = 5.0
QVEL_MAX = 8.0
CONTACT_FORCE_SAFE_MAX = 30.0
ARM_FF_MAX_N = 0.5
ARM_FF_TORQUE_MAX_NM = 0.5
ARM_ACC_MAX_M_S2 = 5.0
DIST_F_MAX_N = 0.5
DIST_M_MAX_NM = 0.5
M_DES_MAX_NM = 15.0
ROTOR_TAU = 0.035
ROTOR_POS = np.array([
    [0.28, 0.22, 0.08],
    [-0.28, 0.22, 0.08],
    [-0.28, -0.22, 0.08],
    [0.28, -0.22, 0.08],
])
ROTOR_SPIN = np.array([1.0, -1.0, 1.0, -1.0])
DRAG_K = 0.018

# Fixed-rotor mixer: [sum T, Mx, My, Mz] = A @ T.
A_MIX = np.vstack([
    np.ones(4),
    ROTOR_POS[:, 1],
    -ROTOR_POS[:, 0],
    DRAG_K * ROTOR_SPIN,
])
A_MIX_PINV = np.linalg.pinv(A_MIX)


def load_model(xml: str | None = None) -> mujoco.MjModel:
    return mujoco.MjModel.from_xml_string(XML.read_text(encoding="utf-8") if xml is None else xml)


def load_model_contact(variant: str) -> mujoco.MjModel:
    """Build the same model with a named wall contact variant for sensitivity scans."""
    variants = {
        "soft": ("0.04 1.0", "0.8 0.90 0.010", "0.5 0.1 0.1"),
        "nominal": ("0.02 1.0", "0.9 0.95 0.001", "0.5 0.1 0.1"),
        "stiff": ("0.005 1.0", "0.98 0.999 0.0001", "0.5 0.1 0.1"),
        "low_friction": ("0.02 1.0", "0.9 0.95 0.001", "0.2 0.05 0.01"),
    }
    if variant not in variants:
        return load_model()
    solref, solimp, friction = variants[variant]
    xml = XML.read_text(encoding="utf-8")
    replacement = (
        f'<geom name="wall_geom" type="box" size="0.18 0.025 0.22" '
        f'solref="{solref}" solimp="{solimp}" friction="{friction}" '
        f'contype="2" conaffinity="1" rgba="0.7 0.7 0.7 0.5"/>'
    )
    import re
    xml = re.sub(r'<geom name="wall_geom"[^>]*/>', replacement, xml)
    return mujoco.MjModel.from_xml_string(xml)


def initial_data(model: mujoco.MjModel) -> mujoco.MjData:
    d = mujoco.MjData(model)
    d.qpos[:] = 0.0
    d.qpos[1] = -0.15
    d.qpos[2] = 1.60
    d.qpos[3] = 1.0
    d.qvel[:] = 0.0
    mujoco.mj_forward(model, d)
    return d


def R_of(d: mujoco.MjData) -> np.ndarray:
    R = np.zeros(9)
    mujoco.mju_quat2Mat(R, d.qpos[3:7])
    return R.reshape(3, 3)


def quat_of_R(R: np.ndarray) -> np.ndarray:
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, R.reshape(9))
    return q


def qmul(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array([
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
    ])


def qconj(q: np.ndarray) -> np.ndarray:
    return np.array([q[0], -q[1], -q[2], -q[3]])


def clip_norm(v: np.ndarray, limit: float) -> np.ndarray:
    n = float(np.linalg.norm(v))
    if n > limit and n > 1e-12:
        return v * (limit / n)
    return v


def rot_x(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rot_z(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def arm_fk(p: np.ndarray, R: np.ndarray, q: np.ndarray) -> dict[str, Any]:
    """3-link arm: j0 yaw z, j1/j2 pitch x; links extend body +y."""
    T0 = R @ rot_z(float(q[0])) @ rot_x(float(q[1]))
    base = p + R @ np.array([0.0, 0.0, -0.08])
    p1 = base + T0 @ np.array([0.0, 0.21, 0.0])
    T1 = T0 @ rot_x(float(q[2]))
    p2 = p1 + T1 @ np.array([0.0, 0.21, 0.0])
    com1 = base + T0 @ np.array([0.0, 0.105, 0.0])
    com2 = p1 + T1 @ np.array([0.0, 0.105, 0.0])
    axis = T1 @ np.array([0.0, 1.0, 0.0])
    return {"base": base, "p1": p1, "ee": p2, "axis": axis, "com1": com1, "com2": com2}


def q_from_ee_target(base_p: np.ndarray, R: np.ndarray, target_world: np.ndarray,
                     q0: float = 0.0) -> np.ndarray:
    """Planar 2R IK, with small q0 yaw kept fixed."""
    base = base_p + R @ np.array([0.0, 0.0, -0.08])
    local = R.T @ (target_world - base)
    y, z = float(local[1]), float(local[2])
    r = math.hypot(y, z)
    l1 = l2 = 0.21
    r = min(r, l1 + l2 - 1e-6)
    c2 = (r * r - l1 * l1 - l2 * l2) / (2 * l1 * l2)
    q2 = math.acos(max(-1.0, min(1.0, c2)))
    q1 = math.atan2(z, y) - math.atan2(l2 * math.sin(q2), l1 + l2 * math.cos(q2))
    return np.array([q0, q1, q2])


def wall_metrics(model: mujoco.MjModel, d: mujoco.MjData) -> dict[str, Any]:
    wall = model.geom("wall_geom").id
    arm_ids = [model.geom("l1_geom").id, model.geom("l2_geom").id]
    base_id = model.geom("base_geom").id
    distances = []
    for gid in arm_ids:
        distances.append(float(mujoco.mj_geomDistance(model, d, gid, wall, 1.0, None)))
    contacts = []
    contact_geom_ids = []
    base_contact = False
    l1_contact = False
    l2_contact = False
    for i in range(d.ncon):
        c = d.contact[i]
        g1, g2 = int(c.geom1), int(c.geom2)
        pair = {g1, g2}
        if wall in pair and base_id in pair:
            base_contact = True
        if wall in pair and arm_ids[0] in pair:
            l1_contact = True
        if wall in pair and arm_ids[1] in pair:
            l2_contact = True
        if wall in pair and any(g in pair for g in arm_ids):
            contact_geom_ids.append([g1, g2])
            force = np.zeros(6)
            mujoco.mj_contactForce(model, d, i, force)
            contacts.append({
                "geom_ids": [g1, g2],
                "dist": float(c.dist),
                "normal_force": float(np.linalg.norm(force[:3])),
            })
    return {
        "min_arm_wall_distance_m": float(min(distances)),
        "arm_contact": bool(contacts),
        "base_contact": bool(base_contact),
        "l1_contact": bool(l1_contact),
        "l2_contact": bool(l2_contact),
        "contact_geom_ids": contact_geom_ids,
        "contact_count": int(len(contacts)),
        "contact_forces_N": [c["normal_force"] for c in contacts],
        "max_contact_force_N": float(max([c["normal_force"] for c in contacts], default=0.0)),
    }


def metrics(model: mujoco.MjModel, d: mujoco.MjData, target: np.ndarray,
            target_axis: np.ndarray | None = None,
            base_target: np.ndarray | None = None) -> dict[str, Any]:
    p = np.asarray(d.qpos[:3], float).copy()
    R = R_of(d)
    q = np.asarray(d.qpos[7:10], float).copy()
    fk = arm_fk(p, R, q)
    ee = fk["ee"]
    axis = fk["axis"]
    if target_axis is None:
        target_axis = np.array([0.0, 1.0, 0.0])
    if base_target is None:
        base_target = np.array([0.0, 0.0, 1.6])
    axis_err = math.degrees(math.acos(float(np.clip(np.dot(axis, target_axis), -1.0, 1.0))))
    wm = wall_metrics(model, d)
    qvel = np.asarray(d.qvel[6:9], float).copy()
    return {
        "p": p, "R": R, "q": q, "ee": ee, "axis": axis,
        "pos_error_m": float(np.linalg.norm(ee - target)),
        "axis_error_deg": float(axis_err),
        "base_pos_error_m": float(np.linalg.norm(p - np.asarray(base_target, float))),
        "base_attitude_deg": float(math.degrees(math.acos(float(np.clip((np.trace(R) - 1) / 2, -1, 1))))),
        "base_vel_m_s": float(np.linalg.norm(d.qvel[:3])),
        "base_world_vel": np.asarray(d.qvel[:3], float).copy(),
        "joint_vel_rad_s": qvel,
        "max_joint_vel_rad_s": float(np.max(np.abs(qvel))),
        **wm,
    }


@dataclass
class ControllerState:
    thrust_actual: np.ndarray = field(default_factory=lambda: np.zeros(4))
    prev_com: np.ndarray | None = None
    prev_com_vel: np.ndarray | None = None
    dist_F: np.ndarray = field(default_factory=lambda: np.zeros(3))
    dist_M: np.ndarray = field(default_factory=lambda: np.zeros(3))


class FRAController:
    """Four controllers sharing the same PX4-like outer loop and arm PD."""

    def __init__(self, mode: str, model: mujoco.MjModel, arm_mass: float = 0.55):
        self.mode = mode
        self.model = model
        self.arm_mass = arm_mass
        self.m1 = 0.30 * (arm_mass / 0.55)
        self.m2 = 0.25 * (arm_mass / 0.55)
        self.m_total = 1.60 + arm_mass
        self.base_mass = 1.60
        self.st = ControllerState()

        # Outer loop gains (identical across A-D so coupling is the variable).
        self.kp_pos = np.array([22.0, 22.0, 30.8])
        self.kd_pos = np.array([8.0, 8.0, 10.0])
        self.ki_pos = np.array([2.0, 2.0, 2.0])
        self.int_e = np.zeros(3)
        self.kp_att = 12.0
        self.kd_att = 2.0
        self.ki_att = 12.0
        self.att_int = np.zeros(3)
        self.kp_arm = np.array([40.0, 28.0, 22.0])
        self.kd_arm = np.array([2.0, 1.2, 1.0])
        self.kv_arm = np.array([10.0, 10.0, 10.0])
        # P7 ablation switches; defaults preserve the P6 behavior exactly.
        self.use_ff = True
        self.use_observer = True
        self.obs_tau = 0.25
        self.ff_max_n = ARM_FF_MAX_N
        self.ff_max_torque = ARM_FF_TORQUE_MAX_NM
        # P9-only open-loop rotor trim; default zero preserves P6/P7/P8 behavior.
        self.rotor_trim = np.zeros(4)

    def _desired_R(self, force_world: np.ndarray) -> np.ndarray:
        z = force_world / max(1e-9, np.linalg.norm(force_world))
        x_ref = np.array([1.0, 0.0, 0.0])
        y = np.cross(z, x_ref)
        if np.linalg.norm(y) < 1e-7:
            y = np.array([0.0, 1.0, 0.0])
        y = y / np.linalg.norm(y)
        x = np.cross(y, z)
        return np.column_stack([x, y, z])

    def _arm_feedforward(self, d: mujoco.MjData, R: np.ndarray, p: np.ndarray,
                         q: np.ndarray, qd: np.ndarray, a_des: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        fk = arm_fk(p, R, q)
        com = (self.m1 * fk["com1"] + self.m2 * fk["com2"]) / self.arm_mass
        # finite-difference COM velocity/acceleration; reset-free but low-passed
        if self.st.prev_com is None:
            vel = np.zeros(3)
        else:
            vel = (com - self.st.prev_com) / DT
        if self.st.prev_com_vel is None:
            acc = np.zeros(3)
        else:
            acc = (vel - self.st.prev_com_vel) / DT
        acc = np.clip(acc, -ARM_ACC_MAX_M_S2, ARM_ACC_MAX_M_S2)
        self.st.prev_com = com.copy()
        self.st.prev_com_vel = vel.copy()
        # Only the part not already represented by the common desired base acceleration.
        f_ff_raw = self.arm_mass * (acc - a_des)
        f_ff = clip_norm(f_ff_raw, self.ff_max_n)
        m_ff_raw = np.cross(com - p, f_ff_raw)
        m_ff = np.cross(com - p, f_ff)
        m_ff = clip_norm(m_ff, self.ff_max_torque)
        return f_ff, m_ff, f_ff_raw, m_ff_raw

    def step(self, model: mujoco.MjModel, d: mujoco.MjData, target: np.ndarray,
             q_des: np.ndarray, qd_des: np.ndarray, contact_task: bool) -> tuple[np.ndarray, dict[str, Any]]:
        p = np.asarray(d.qpos[:3], float).copy()
        R = R_of(d)
        v = np.asarray(d.qvel[:3], float).copy()
        omega_world = np.asarray(d.qvel[3:6], float).copy()
        omega_body = R.T @ omega_world
        q = np.asarray(d.qpos[7:10], float).copy()
        qd = np.asarray(d.qvel[6:9], float).copy()

        # PX4-like position/attitude loop.
        e_p = target - p
        self.int_e = np.clip(self.int_e + e_p * DT, -0.12, 0.12)
        v_des = np.zeros(3)
        a_des = self.kp_pos * e_p + self.kd_pos * (v_des - v) + self.ki_pos * self.int_e
        f_des_world = self.m_total * (a_des + np.array([0.0, 0.0, 9.81]))
        m_des_body = np.zeros(3)
        f_ff_world = np.zeros(3)
        m_ff_world = np.zeros(3)
        f_ff_pre = np.zeros(3)
        m_ff_pre = np.zeros(3)

        if self.mode in ("B", "C", "D") and self.use_ff:
            f_ff_world, m_ff_world, f_ff_pre, m_ff_pre = self._arm_feedforward(d, R, p, q, qd, a_des)
            f_des_world = f_des_world + f_ff_world

        # C: momentum-residual disturbance observer (force only; torque via COM lever).
        if self.mode == "C" and self.use_observer:
            f_rotor_world = R @ np.array([0.0, 0.0, float(np.sum(self.st.thrust_actual))])
            f_ext_meas = self.m_total * np.asarray(d.qacc[:3], float) - f_rotor_world - self.m_total * np.array([0.0, 0.0, -9.81])
            f_ext_meas = clip_norm(f_ext_meas, DIST_F_MAX_N)
            alpha = DT / (self.obs_tau + DT)
            self.st.dist_F = (1.0 - alpha) * self.st.dist_F + alpha * f_ext_meas
            self.st.dist_F = clip_norm(self.st.dist_F, DIST_F_MAX_N)
            fk = arm_fk(p, R, q)
            com = (self.m1 * fk["com1"] + self.m2 * fk["com2"]) / self.arm_mass
            self.st.dist_M = clip_norm(np.cross(com - p, self.st.dist_F), DIST_M_MAX_NM)
            f_des_world = f_des_world - self.st.dist_F
            m_des_body = m_des_body - R.T @ self.st.dist_M

        if self.mode in ("B", "C", "D"):
            m_des_body = m_des_body + R.T @ m_ff_world

        # Common PX4-like attitude control.
        R_des = self._desired_R(f_des_world)
        q_des_att = quat_of_R(R_des)
        q_cur = np.asarray(d.qpos[3:7], float)
        q_err = qmul(qconj(q_des_att), q_cur)
        if q_err[0] < 0:
            q_err = -q_err
        self.att_int = np.clip(self.att_int + q_err[1:] * DT, -0.5, 0.5)
        torque_body = (-self.kp_att * 2.0 * q_err[1:]
                       - self.kd_att * omega_body
                       - self.ki_att * self.att_int)
        m_des_body = m_des_body + torque_body
        m_des_body = np.clip(m_des_body, -M_DES_MAX_NM, M_DES_MAX_NM)

        # Arm PD + gravity/bias feedforward.
        tau = self.kp_arm * (q_des - q) + self.kd_arm * (qd_des - qd)
        tau = tau + np.asarray(d.qfrc_bias[6:9], float)
        if self.mode == "D":
            # Joint inverse-dynamics correction: desired joint acceleration.
            qdd_des = self.kp_arm * (q_des - q) + self.kd_arm * (qd_des - qd)
            d.qacc[:] = 0.0
            d.qacc[6:9] = qdd_des
            mujoco.mj_inverse(model, d)
            tau = np.asarray(d.qfrc_inverse[6:9], float)
        qvel_excess = qd - np.clip(qd, -QVEL_MAX, QVEL_MAX)
        tau = tau - self.kv_arm * qvel_excess
        tau = np.clip(tau, -TAU_MAX, TAU_MAX)

        # Fixed-rotor mixer: force + body torque -> 4 thrust commands.
        fz = float(np.linalg.norm(f_des_world))
        cmd = A_MIX_PINV @ np.array([fz, m_des_body[0], m_des_body[1], m_des_body[2]])
        cmd_untrimmed = cmd.copy()
        cmd = cmd + np.asarray(self.rotor_trim, float)
        cmd = np.clip(cmd, 0.0, THRUST_MAX)
        mix_des = np.array([fz, m_des_body[0], m_des_body[1], m_des_body[2]])
        alloc_residual = float(np.linalg.norm(A_MIX @ cmd - mix_des))
        alpha = 1.0 - math.exp(-DT / ROTOR_TAU)
        self.st.thrust_actual += alpha * (cmd - self.st.thrust_actual)
        self.st.thrust_actual = np.clip(self.st.thrust_actual, 0.0, THRUST_MAX)

        # Apply rotor forces at fixed rotor points, plus rotor drag torque.
        f_body = np.zeros(3)
        m_body = np.zeros(3)
        for i in range(4):
            fi = np.array([0.0, 0.0, float(self.st.thrust_actual[i])])
            f_body += fi
            m_body += np.cross(ROTOR_POS[i], fi)
            m_body[2] += DRAG_K * ROTOR_SPIN[i] * float(self.st.thrust_actual[i])
        f_world = R @ f_body
        m_world = R @ m_body
        base_id = model.body("base").id
        d.xfrc_applied[:] = 0.0
        d.xfrc_applied[base_id, :3] = f_world
        d.xfrc_applied[base_id, 3:] = m_world
        d.qfrc_applied[:] = 0.0
        d.qfrc_applied[6:9] = tau

        info = {
            "cmd_thrust_N": cmd.tolist(),
            "cmd_thrust_untrimmed_N": cmd_untrimmed.tolist(),
            "rotor_trim_N": np.asarray(self.rotor_trim, float).tolist(),
            "mix_des": [fz, float(m_des_body[0]), float(m_des_body[1]), float(m_des_body[2])],
            "f_des_world": np.asarray(f_des_world, float).tolist(),
            "m_des_body": np.asarray(m_des_body, float).tolist(),
            "actual_thrust_N": self.st.thrust_actual.tolist(),
            "cmd_tau_Nm": tau.tolist(),
            "motor_saturated": bool(np.any(cmd >= THRUST_MAX - 1e-6)),
            "joint_torque_saturated": bool(np.any(np.abs(tau) >= TAU_MAX - 1e-6)),
            "f_ff_norm_N": float(np.linalg.norm(f_ff_world)),
            "m_ff_norm_Nm": float(np.linalg.norm(m_ff_world)),
            "f_ff_pre_norm_N": float(np.linalg.norm(f_ff_pre)),
            "m_ff_pre_norm_Nm": float(np.linalg.norm(m_ff_pre)),
            "f_ff_world": f_ff_world.tolist(),
            "m_ff_world": m_ff_world.tolist(),
            "f_ff_frame": "world",
            "m_ff_frame": "body",
            "ff_clip_force": bool(np.linalg.norm(f_ff_pre) > self.ff_max_n + 1e-9),
            "ff_clip_torque": bool(np.linalg.norm(m_ff_pre) > self.ff_max_torque + 1e-9),
            "dist_F_world": self.st.dist_F.tolist(),
            "dist_M_world": self.st.dist_M.tolist(),
            "dist_F_norm_N": float(np.linalg.norm(self.st.dist_F)),
            "dist_M_norm_Nm": float(np.linalg.norm(self.st.dist_M)),
            "f_des_norm_N": float(np.linalg.norm(f_des_world)),
            "m_des_norm_Nm": float(np.linalg.norm(m_des_body)),
            "int_e_norm": float(np.linalg.norm(self.int_e)),
            "att_int_norm": float(np.linalg.norm(self.att_int)),
            "alloc_residual": float(alloc_residual),
            "mode": self.mode,
        }
        return tau, info


def run_scenario(mode: str, scenario: str, duration: float = 2.5, *,
                 arm_mass_scale: float = 1.0, phase: float = 0.0,
                 joint_freq: float | None = None, approach_speed: float | None = None,
                 contact_variant: str = "nominal") -> dict[str, Any]:
    model = load_model_contact(contact_variant)
    if abs(arm_mass_scale - 1.0) > 1e-12:
        for body_name in ("arm_base", "l2"):
            bid = model.body(body_name).id
            model.body_mass[bid] *= arm_mass_scale
            model.body_inertia[bid] *= arm_mass_scale
    d = initial_data(model)
    ctrl = FRAController(mode, model, arm_mass=0.55 * arm_mass_scale)
    n = int(round(duration / DT))
    t = np.arange(n) * DT

    # Scenario definitions.
    base_target = np.array([0.0, -0.150, 1.6])
    base_target_start = np.array([0.0, -0.150, 1.6])
    base_target_final = np.array([0.0, -0.150, 1.6])
    target_axis = np.array([0.0, 1.0, 0.0])
    contact_task = scenario in ("contact_controlled", "contact_sustained", "contact_safe")
    contact_safe = scenario == "contact_safe"
    if contact_safe:
        base_target_final = np.array([0.0, 0.0055, 1.6])
        base_target = base_target_final.copy()
        target = np.array([0.0, 0.4255, 1.52])
    elif contact_task:
        base_target[1] = 0.006 if scenario == "contact_controlled" else 0.008
        base_target_final = base_target.copy()
        target = np.array([0.0, 0.4245, 1.52])
    elif scenario == "ee_free":
        target = np.array([0.0, 0.390, 1.52])
        base_target_final = base_target.copy()
    elif scenario == "hover_folded":
        target = np.array([0.0, -0.15, 1.60])
        base_target_final = base_target.copy()
    else:
        target = np.array([0.0, 0.270, 1.52])
        base_target_final = base_target.copy()

    log = []
    t_comp = 0.0
    for k in range(n):
        base_target_k = base_target
        if contact_safe:
            travel = float(abs(base_target_final[1] - base_target_start[1]))
            if approach_speed is not None and approach_speed > 0.0:
                ramp_time = travel / approach_speed
            else:
                ramp_time = 3.0
            s = min(1.0, float(t[k]) / max(1e-9, ramp_time))
            s = s * s * (3.0 - 2.0 * s)
            base_target_k = base_target_start + s * (base_target_final - base_target_start)
        if scenario == "slow_arm":
            freq = 0.5 if joint_freq is None else joint_freq
            q = np.array([0.0, 0.35 * math.sin(2 * math.pi * freq * t[k] + phase), 0.20 * math.sin(2 * math.pi * freq * t[k] + 0.5 + phase)])
            qd = np.array([0.0, 0.35 * 2 * math.pi * freq * math.cos(2 * math.pi * freq * t[k] + phase), 0.20 * 2 * math.pi * freq * math.cos(2 * math.pi * freq * t[k] + 0.5 + phase)])
        elif scenario == "fast_arm":
            freq = 2.0 if joint_freq is None else joint_freq
            q = np.array([0.0, 0.50 * math.sin(2 * math.pi * freq * t[k] + phase), 0.30 * math.sin(2 * math.pi * freq * t[k] + 0.3 + phase)])
            qd = np.array([0.0, 0.50 * 2 * math.pi * freq * math.cos(2 * math.pi * freq * t[k] + phase), 0.30 * 2 * math.pi * freq * math.cos(2 * math.pi * freq * t[k] + 0.3 + phase)])
        elif contact_safe:
            p_nom = base_target_final
            R0 = R_of(d)
            q = q_from_ee_target(p_nom, R0, target, 0.0)
            qd = np.zeros(3)
        elif scenario == "hover_folded":
            q = np.array([0.0, 1.20, 2.00])
            qd = np.zeros(3)
        elif scenario in ("ee_free", "contact_controlled", "contact_sustained"):
            p0 = np.array(d.qpos[:3])
            R0 = R_of(d)
            q = q_from_ee_target(p0, R0, target, 0.0)
            qd = np.zeros(3)
        else:  # hover_static
            q = np.zeros(3)
            qd = np.zeros(3)

        t0 = time.perf_counter()
        tau, info = ctrl.step(model, d, base_target_k, q, qd, contact_task)
        t_comp += time.perf_counter() - t0
        mujoco.mj_step(model, d)
        m = metrics(model, d, target, target_axis, base_target_k)
        m.update({
            "t": float(t[k]),
            "index": k,
            "thrust_cmd_N": float(np.max(info["cmd_thrust_N"])),
            "cmd_tau_Nm": [float(z) for z in tau],
            "q_des": q.tolist(),
            "q": m["q"].tolist(),
            "qvel": m["joint_vel_rad_s"].tolist(),
            "joint_track_error_rad": float(np.max(np.abs(q - m["q"]))),
            "f_ff_norm_N": info["f_ff_norm_N"],
            "m_ff_norm_Nm": info["m_ff_norm_Nm"],
            "dist_F_norm_N": info["dist_F_norm_N"],
            "dist_M_norm_Nm": info["dist_M_norm_Nm"],
        })
        log.append(m)

    arr = {k: np.array([r[k] for r in log]) for k in [
        "pos_error_m", "axis_error_deg", "base_pos_error_m", "base_attitude_deg",
        "base_vel_m_s", "min_arm_wall_distance_m", "max_contact_force_N",
        "max_joint_vel_rad_s", "joint_track_error_rad", "contact_count",
    ]}
    final = log[-1]
    ncon_steps = sum(1 for r in log if r["contact_count"] > 0)
    max_contact = float(arr["max_contact_force_N"].max())
    min_wall = float(arr["min_arm_wall_distance_m"].min())
    max_side = float(max(abs(r["p"][1]) for r in log))
    max_joint_v = float(arr["max_joint_vel_rad_s"].max())
    n_term = max(1, int(round(0.5 / DT)))
    terminal_base_pos = float(arr["base_pos_error_m"][-n_term:].max())
    terminal_base_att = float(arr["base_attitude_deg"][-n_term:].max())
    terminal_base_vel = float(arr["base_vel_m_s"][-n_term:].max())

    if scenario in ("hover_static", "hover_folded"):
        task_error = terminal_base_pos
        task_success = bool(terminal_base_pos <= 0.02 and terminal_base_att <= 5.0)
    elif scenario in ("slow_arm", "fast_arm"):
        task_error = float(np.sqrt(np.mean(arr["joint_track_error_rad"] ** 2)))
        task_success = bool(task_error <= 0.12 and np.max(arr["base_attitude_deg"]) <= 15.0)
    elif scenario == "ee_free":
        task_error = float(np.max(arr["pos_error_m"][-int(0.5 / DT):]))
        task_success = bool(task_error <= POS_TOL and np.max(arr["axis_error_deg"][-int(0.5 / DT):]) <= AXIS_TOL_DEG and ncon_steps == 0)
    elif scenario in ("contact_controlled", "contact_sustained"):
        task_error = float(np.max(arr["pos_error_m"][-int(0.5 / DT):]))
        task_success = bool(task_error <= POS_TOL and max_contact > 0.0)
    else:  # contact_safe: terminate on wall at low speed with a bounded force
        task_error = float(np.max(arr["pos_error_m"][-int(0.5 / DT):]))
        task_success = bool(task_error <= POS_TOL and max_contact > 0.0)
    flight_stable = bool(np.max(arr["base_pos_error_m"]) <= 0.05 and np.max(arr["base_attitude_deg"]) <= 10.0 and np.max(arr["base_vel_m_s"]) <= 0.25)
    terminal_flight_stable = bool(terminal_base_pos <= 0.05 and terminal_base_att <= 10.0 and terminal_base_vel <= 0.25)
    if contact_task:
        safety_ok = bool(min_wall >= -0.001 and not any(r["base_contact"] for r in log) and max_side <= BASE_Y_MAX and max_contact <= CONTACT_FORCE_SAFE_MAX)
    else:
        safety_ok = bool(min_wall >= WALL_CLEAR_MIN and ncon_steps == 0 and max_side <= BASE_Y_MAX)
    contact_safe_positive = bool(contact_task and task_success and safety_ok and ncon_steps > 0)
    saturation = bool(np.max([np.max(r["thrust_cmd_N"]) for r in log]) >= THRUST_MAX - 1e-6 or
                      np.max([np.max(np.abs(r["cmd_tau_Nm"])) for r in log]) >= TAU_MAX - 1e-6)

    return {
        "mode": mode, "scenario": scenario, "duration_s": duration, "steps": n,
        "task_success": task_success, "task_error": task_error,
        "flight_stable": flight_stable, "safety_ok": safety_ok,
        "contact_safe_positive": contact_safe_positive,
        "terminal_flight_stable": terminal_flight_stable,
        "actuator_saturation": saturation,
        "contact_force_limit_N": CONTACT_FORCE_SAFE_MAX,
        "max_base_pos_error_m": float(arr["base_pos_error_m"].max()),
        "max_base_attitude_deg": float(arr["base_attitude_deg"].max()),
        "max_base_vel_m_s": float(arr["base_vel_m_s"].max()),
        "terminal_base_pos_error_m": terminal_base_pos,
        "terminal_base_attitude_deg": terminal_base_att,
        "terminal_base_vel_m_s": terminal_base_vel,
        "max_side_m": max_side,
        "min_wall_clearance_m": min_wall,
        "contact_steps": int(ncon_steps),
        "max_contact_force_N": max_contact,
        "max_joint_velocity_rad_s": max_joint_v,
        "joint_velocity_limit_rad_s": QVEL_MAX,
        "max_thrust_N": float(max(np.max(r["thrust_cmd_N"]) for r in log)),
        "max_tau_Nm": float(max(np.max(np.abs(r["cmd_tau_Nm"])) for r in log)),
        "final_pos_error_mm": float(1000 * final["pos_error_m"]),
        "final_axis_error_deg": float(final["axis_error_deg"]),
        "final_base_pos": final["p"].tolist(),
        "final_q": list(final["q"]),
        "compute_ms_mean": float(1000.0 * t_comp / n),
        "notes": "PX4-like outer loop in MuJoCo; not native PX4 SITL.",
    }


