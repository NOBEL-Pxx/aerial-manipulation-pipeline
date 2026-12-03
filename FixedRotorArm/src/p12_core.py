"""P7 shared simulation core: same frozen model/controller, detailed logging.

No new controller. The only source-level additions are default-off/on switches
for the P7.3 fairness ablation; their defaults reproduce the P6 controller.
"""
from __future__ import annotations

import math
from pathlib import Path
from typing import Any

import mujoco
import numpy as np

import fra_lib as fl

HERE = Path(__file__).resolve().parents[1]
CONTACT_EFFECTIVE_MIN_N = 5.0
CONTACT_EFFECTIVE_MIN_DURATION_S = 0.20
LOSS_POS_M = 0.50
LOSS_ATT_DEG = 45.0
LOSS_QVEL = 20.0


def ref_fast_arm(t: float, freq_hz: float, phase: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    w = 2.0 * math.pi * freq_hz
    a1, a2 = 0.50, 0.30
    ph1, ph2 = phase, phase + 0.30
    q = np.array([0.0, a1 * math.sin(w * t + ph1), a2 * math.sin(w * t + ph2)])
    qd = np.array([0.0, a1 * w * math.cos(w * t + ph1), a2 * w * math.cos(w * t + ph2)])
    qdd = np.array([0.0, -a1 * w * w * math.sin(w * t + ph1), -a2 * w * w * math.sin(w * t + ph2)])
    return q, qd, qdd


def _quintic_start(q0: float, qd0: float, qdd0: float, q1: float, qd1: float,
                    qdd1: float, T: float) -> tuple[float, float, float, float, float, float]:
    """Quintic coefficients in normalized time s=t/T."""
    a0 = q0
    a1 = qd0 * T
    a2 = qdd0 * T * T / 2.0
    delta = q1 - q0
    a3 = 10.0 * delta - 6.0 * qd0 * T - 4.0 * qd1 * T - 1.5 * qdd0 * T * T + 0.5 * qdd1 * T * T
    a4 = -15.0 * delta + 8.0 * qd0 * T + 7.0 * qd1 * T + 1.5 * qdd0 * T * T - qdd1 * T * T
    a5 = 6.0 * delta - 3.0 * qd0 * T - 3.0 * qd1 * T - 0.5 * qdd0 * T * T + 0.5 * qdd1 * T * T
    return a0, a1, a2, a3, a4, a5


def ref_fast_arm_smooth(t: float, freq_hz: float, phase: float, ramp_s: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Start from rest at the actual initial state and enter the periodic reference.

    For t > ramp_s this is exactly ref_fast_arm(t). At t = ramp_s position,
    velocity and acceleration match the original reference.
    """
    q_orig, qd_orig, qdd_orig = ref_fast_arm(t, freq_hz, phase)
    if t >= ramp_s:
        return q_orig, qd_orig, qdd_orig
    q_end, qd_end, qdd_end = ref_fast_arm(ramp_s, freq_hz, phase)
    s = max(0.0, t) / ramp_s
    q = np.zeros(3)
    qd = np.zeros(3)
    qdd = np.zeros(3)
    for j in range(3):
        a0, a1, a2, a3, a4, a5 = _quintic_start(0.0, 0.0, 0.0,
                                                  float(q_end[j]), float(qd_end[j]),
                                                  float(qdd_end[j]), ramp_s)
        q[j] = a0 + a1 * s + a2 * s**2 + a3 * s**3 + a4 * s**4 + a5 * s**5
        qd[j] = (a1 + 2 * a2 * s + 3 * a3 * s**2 + 4 * a4 * s**3 + 5 * a5 * s**4) / ramp_s
        qdd[j] = (2 * a2 + 6 * a3 * s + 12 * a4 * s**2 + 20 * a5 * s**3) / (ramp_s * ramp_s)
    return q, qd, qdd



def load_no_wall_model() -> mujoco.MjModel:
    xml = fl.XML.read_text(encoding="utf-8")
    xml = xml.replace('<body name="wall" pos="0 0.475 1.60">', '<body name="wall" pos="0 5.0 1.60">')
    return mujoco.MjModel.from_xml_string(xml)


def _contact_details(model: mujoco.MjModel, d: mujoco.MjData) -> dict[str, Any]:
    """P12 contact extraction.

    The P11 summary used only f6[0] (correct normal component).  This version
    also keeps the contact point and the tangential component so that the
    diagnostics can distinguish a normal force from a total contact norm.
    """
    wall = model.geom("wall_geom").id
    arm_ids = {model.geom("l1_geom").id, model.geom("l2_geom").id}
    base_id = model.geom("base_geom").id
    normal_forces = []
    tangent_forces = []
    contact_points = []
    contact_dists = []
    contact_rows = []
    penetrations = []
    base_contact = False
    arm_contact = False
    l1_contact = False
    l2_contact = False
    for i in range(d.ncon):
        c = d.contact[i]
        g1, g2 = int(c.geom1), int(c.geom2)
        pair = {g1, g2}
        if wall in pair and base_id in pair:
            base_contact = True
        if wall in pair and model.geom("l1_geom").id in pair:
            l1_contact = True
        if wall in pair and model.geom("l2_geom").id in pair:
            l2_contact = True
        if wall in pair and any(g in pair for g in arm_ids):
            arm_contact = True
            f6 = np.zeros(6)
            mujoco.mj_contactForce(model, d, i, f6)
            normal_forces.append(abs(float(f6[0])))
            tangent_forces.append(float(np.hypot(f6[1], f6[2])))
            contact_points.append([float(x) for x in c.pos])
            contact_dists.append(float(c.dist))
            contact_rows.append({
                "geom1": g1, "geom2": g2, "dist_m": float(c.dist),
                "normal_force_N": abs(float(f6[0])),
                "tangent_force_N": float(np.hypot(f6[1], f6[2])),
                "f6": [float(x) for x in f6],
                "frame": [float(x) for x in np.asarray(c.frame, float).reshape(-1)],
                "pos_m": [float(x) for x in c.pos],
            })
            penetrations.append(max(0.0, -float(c.dist)))
    return {
        "ncon": int(d.ncon),
        "arm_contact": bool(arm_contact),
        "base_contact": bool(base_contact),
        "l1_contact": bool(l1_contact),
        "l2_contact": bool(l2_contact),
        "max_normal_force_N": float(max(normal_forces, default=0.0)),
        "sum_normal_force_N": float(sum(normal_forces)),
        "sum_tangent_force_N": float(sum(tangent_forces)),
        "max_tangent_force_N": float(max(tangent_forces, default=0.0)),
        "contact_points_m": contact_points,
        "contact_dists_m": contact_dists,
        "contact_rows": contact_rows,
        "max_penetration_m": float(max(penetrations, default=0.0)),
    }


def _energy(model: mujoco.MjModel, d: mujoco.MjData) -> float:
    try:
        mujoco.mj_energyPos(model, d)
        mujoco.mj_energyVel(model, d)
        return float(d.energy[0] + d.energy[1])
    except Exception:
        return float("nan")


def simulate(mode: str, scenario: str, *, duration: float | None = None,
             arm_mass_kg: float = 0.55, joint_freq_hz: float = 2.0,
             phase: float = 0.0, approach_speed: float | None = None,
             contact_variant: str = "nominal", dt_phys: float = fl.DT,
             use_ff: bool = True, use_observer: bool = True,
             obs_tau: float = 0.25, ff_max_n: float = 0.5,
             ff_max_torque: float = 0.5, collect_log: bool = True,
             ref_mode: str = "original", smooth_ramp_s: float = 0.20,
             tau_bias_fn=None, initial_q_offset=None,
             initial_qd_offset=None, initial_base_offset=None,
             rotor_trim=None, base_target_offset=None,
             ee_target_offset=None,
             force_des_N=None, force_kp_m_per_N=2e-4, force_ki_m_per_N_s=5e-5,
             force_penetration_max_m=0.02,
             force_anti_windup: bool = False,
             retreat_start_s=None, retreat_distance_m=0.03,
             retreat_ramp_s=1.0, retreat_mode: str = "legacy",
             force_exit_ramp_s: float | None = None,
             arm_base_mode: str = "command",
             force_base_gain: float = 1.0,
             base_retreat_distance_m: float | None = None) -> dict[str, Any]:
    model = fl.load_model_contact(contact_variant)
    model.opt.timestep = dt_phys
    scale = arm_mass_kg / 0.55
    if abs(scale - 1.0) > 1e-12:
        for body_name in ("arm_base", "l2"):
            bid = model.body(body_name).id
            model.body_mass[bid] *= scale
            model.body_inertia[bid] *= scale
    d = fl.initial_data(model)
    if initial_base_offset is not None:
        d.qpos[:3] += np.asarray(initial_base_offset, float)
    if initial_q_offset is not None:
        d.qpos[7:10] += np.asarray(initial_q_offset, float)
    if initial_qd_offset is not None:
        d.qvel[6:9] += np.asarray(initial_qd_offset, float)
    mujoco.mj_forward(model, d)
    ctrl = fl.FRAController(mode, model, arm_mass=arm_mass_kg)
    ctrl.use_ff = use_ff
    ctrl.use_observer = use_observer
    ctrl.obs_tau = obs_tau
    ctrl.ff_max_n = ff_max_n
    ctrl.ff_max_torque = ff_max_torque
    if rotor_trim is not None:
        ctrl.rotor_trim = np.asarray(rotor_trim, float).copy()

    base_target_start = np.array([0.0, -0.150, 1.6])
    base_target_final = base_target_start.copy()
    target_axis = np.array([0.0, 1.0, 0.0])
    contact_task = scenario == "contact_safe"
    if scenario == "fast_arm":
        target = np.array([0.0, 0.270, 1.52])
        if duration is None:
            duration = 3.0
    elif contact_task:
        base_target_final = np.array([0.0, 0.0055, 1.6])
        target = np.array([0.0, 0.4255, 1.52])
        if duration is None:
            speed = 0.05 if approach_speed is None else approach_speed
            travel = abs(base_target_final[1] - base_target_start[1])
            duration = max(2.5, travel / max(1e-9, speed) + 1.5)
    else:
        target = np.array([0.0, 0.390, 1.52])
        if duration is None:
            duration = 2.5
    if base_target_offset is not None:
        off = np.asarray(base_target_offset, float)
        base_target_start = base_target_start + off
        base_target_final = base_target_final + off
        target = target + off
    if ee_target_offset is not None:
        target = target + np.asarray(ee_target_offset, float)

    n_ctrl = int(round(duration / fl.DT))
    substeps = max(1, int(round(fl.DT / dt_phys)))
    if abs(substeps * dt_phys - fl.DT) > 1e-12:
        raise ValueError("dt_phys must divide the 0.0025 s control period exactly")
    t = np.arange(n_ctrl) * fl.DT
    log = []
    prev_ee = None
    prev_com = None
    first = {}
    t_comp = 0.0
    force_penetration = 0.0
    force_meas_prev = 0.0
    contact_force_state = 0.0
    force_contact_latched = False
    force_control_started = False
    force_exit_started = False
    force_penetration_at_exit = 0.0
    force_exit_ramp = float(retreat_ramp_s if force_exit_ramp_s is None else force_exit_ramp_s)
    if retreat_mode not in ("legacy", "force_exit"):
        raise ValueError(f"unknown retreat_mode {retreat_mode!r}")
    if arm_base_mode not in ("command", "actual"):
        raise ValueError(f"unknown arm_base_mode {arm_base_mode!r}")
    if not (0.0 <= float(force_base_gain) <= 1.0):
        raise ValueError("force_base_gain must be in [0,1]")

    for k in range(n_ctrl):
        base_target_k = base_target_start
        target_k = target.copy()
        if contact_task:
            travel = float(abs(base_target_final[1] - base_target_start[1]))
            speed = 0.05 if approach_speed is None else approach_speed
            ramp_time = travel / max(1e-9, speed)
            s = min(1.0, float(t[k]) / max(1e-9, ramp_time))
            s = s * s * (3.0 - 2.0 * s)
            base_target_k = base_target_start + s * (base_target_final - base_target_start)

            # Optional slow retreat: both the base reference and the end-effector
            # target move back together, so contact is released rather than the
            # arm being stretched against a receding base.
            retreat = 0.0
            if retreat_start_s is not None and t[k] >= retreat_start_s:
                sr = min(1.0, (float(t[k]) - retreat_start_s) / max(1e-9, retreat_ramp_s))
                sr = sr * sr * (3.0 - 2.0 * sr)
                retreat = retreat_distance_m * sr

            # Optional position-force admittance loop. It acts on the previous
            # measured normal force; zero force keeps the nominal surface target.
            force_effective = 0.0
            force_control_active = False
            phase = ("approach" if t[k] < 2.95 else
                     "establish" if t[k] < 3.05 else
                     "hold" if t[k] < (retreat_start_s if retreat_start_s is not None else 3.80) else
                     "retreat")
            if force_des_N is not None and force_control_started:
                if retreat_start_s is None or t[k] < retreat_start_s:
                    err_f = float(force_des_N) - float(force_meas_prev)
                    du = force_kp_m_per_N * err_f + force_ki_m_per_N_s * err_f * fl.DT
                    if force_anti_windup:
                        # Conditional integration: do not integrate further into
                        # an already saturated positive/negative penetration bound.
                        if force_penetration >= force_penetration_max_m and du > 0.0:
                            du = 0.0
                        if force_penetration <= 0.0 and du < 0.0:
                            du = 0.0
                    force_penetration = float(np.clip(
                        force_penetration + du, 0.0, force_penetration_max_m))
                    force_control_active = True
                    force_effective = force_penetration
                elif retreat_mode == "force_exit":
                    # BASELINE_REVISION: switch off the force channel at contact
                    # exit, ramp its stored penetration offset to zero instead of
                    # freezing it, and let the retreat trajectory move the arm
                    # clear. This prevents the contact target from remaining
                    # displaced into the wall after the retreat starts.
                    if not force_exit_started:
                        force_penetration_at_exit = float(force_penetration)
                        force_exit_started = True
                    se = min(1.0, (float(t[k]) - float(retreat_start_s)) /
                             max(1e-9, force_exit_ramp))
                    se = se * se * (3.0 - 2.0 * se)
                    force_penetration = force_penetration_at_exit * (1.0 - se)
                    force_effective = force_penetration
                    force_control_active = False
                else:
                    # Legacy P7/P9/P10 behaviour: frozen penetration offset.
                    force_effective = force_penetration
                    force_control_active = False

            target_k = target.copy()
            target_k[1] += force_effective - retreat
            base_retreat = retreat if base_retreat_distance_m is None else float(base_retreat_distance_m)
            base_target_k[1] += force_base_gain * force_effective
            base_target_k[1] -= base_retreat
            p_nom = base_target_final.copy()
            p_nom[1] += force_base_gain * force_effective
            p_nom[1] -= base_retreat
            R0 = fl.R_of(d)
            p_for_arm = np.asarray(d.qpos[:3], float) if arm_base_mode == "actual" else p_nom
            q = fl.q_from_ee_target(p_for_arm, R0, target_k, 0.0)
            qd = np.zeros(3)
            qdd = np.zeros(3)
        else:
            if ref_mode == "smooth":
                q, qd, qdd = ref_fast_arm_smooth(float(t[k]), joint_freq_hz, phase, smooth_ramp_s)
            elif ref_mode == "original":
                q, qd, qdd = ref_fast_arm(float(t[k]), joint_freq_hz, phase)
            else:
                raise ValueError(f"unknown ref_mode {ref_mode!r}")
        t0 = __import__("time").perf_counter()
        tau, info = ctrl.step(model, d, base_target_k, q, qd, contact_task)
        tau_applied = np.asarray(tau, float).copy()
        if tau_bias_fn is not None:
            tau_applied = np.clip(tau_applied + np.asarray(tau_bias_fn(float(t[k])), float),
                                  -fl.TAU_MAX, fl.TAU_MAX)
            d.qfrc_applied[6:9] = tau_applied
        t_comp += __import__("time").perf_counter() - t0

        # P12 synchronization: all logged rigid-body/contact quantities are
        # sampled after the same mj_step.  The P11 row sampled R/EE before
        # the step but contact force after it; this version removes that 2.5 ms
        # timestamp skew from the diagnostic trajectory.
        for j in range(substeps):
            mujoco.mj_step(model, d)

        p = np.asarray(d.qpos[:3], float).copy()
        R = fl.R_of(d)
        q_act = np.asarray(d.qpos[7:10], float).copy()
        qd_act = np.asarray(d.qvel[6:9], float).copy()
        fk = fl.arm_fk(p, R, q_act)
        ee = fk["ee"]
        ee_vel = np.zeros(3) if prev_ee is None else (ee - prev_ee) / fl.DT
        prev_ee = ee.copy()
        fs = fl.wall_metrics(model, d)
        cd = _contact_details(model, d)
        base_att = float(math.degrees(math.acos(float(np.clip((np.trace(R) - 1) / 2, -1, 1)))))
        thrust_tilt = float(math.degrees(math.acos(float(np.clip(R[2, 2], -1.0, 1.0)))))
        base_pos_err = float(np.linalg.norm(p - base_target_k))
        robot_names = ("base", "arm_base", "l2")
        robot_ids = [model.body(n).id for n in robot_names]
        m_robot = float(sum(float(model.body_mass[bid]) for bid in robot_ids))
        com = np.zeros(3)
        for bid in robot_ids:
            com += float(model.body_mass[bid]) * np.asarray(d.xipos[bid], float)
        com = com / m_robot
        com_vel = np.zeros(3) if prev_com is None else (com - prev_com) / fl.DT
        prev_com = com.copy()
        rotor_force_world = R @ np.array([0.0, 0.0, float(np.sum(ctrl.st.thrust_actual))])
        row = {
            "t": float(t[k]),
            "phase": phase if contact_task else "free",
            "force_control_active": bool(force_control_active) if contact_task else False,
            "force_penetration_m": float(force_penetration) if contact_task else 0.0,
            "force_effective_m": float(force_effective) if contact_task else 0.0,
            "retreat_m": float(retreat) if contact_task else 0.0,
            "target_y_m": float(target_k[1]) if contact_task else float("nan"),
            "base_target_y_m": float(base_target_k[1]) if contact_task else float("nan"),
            "force_meas_prev_N": float(force_meas_prev) if contact_task else 0.0,
            "force_des_N": float(force_des_N) if (contact_task and force_des_N is not None) else None,
            "base_p": p.tolist(),
            "base_v": np.asarray(d.qvel[:3], float).tolist(),
            "base_omega": np.asarray(d.qvel[3:6], float).tolist(),
            "base_att_deg": base_att,
            "base_rot_deg": base_att,
            "thrust_tilt_deg": thrust_tilt,
            "base_R": R.tolist(),
            "base_pos_err_m": base_pos_err,
            "com_world": com.tolist(),
            "com_vel": com_vel.tolist(),
            "rotor_force_world": rotor_force_world.tolist(),
            "sum_thrust_N": float(np.sum(ctrl.st.thrust_actual)),
            "q_des": q.tolist(),
            "qd_des": qd.tolist(),
            "qdd_des": qdd.tolist(),
            "q": q_act.tolist(),
            "qd": qd_act.tolist(),
            "qdd": np.asarray(d.qacc[6:9], float).tolist(),
            "joint_track_error_rad": float(np.max(np.abs(q - q_act))),
            "tau_cmd": tau.tolist(),
            "tau_applied": tau_applied.tolist(),
            "tau_sat": bool(info["joint_torque_saturated"]),
            "ff_clip_force": bool(info["ff_clip_force"]),
            "ff_clip_torque": bool(info["ff_clip_torque"]),
            "qvel_excess": float(max(0.0, np.max(np.abs(qd_act)) - fl.QVEL_MAX)),
            "thrust_cmd": info["cmd_thrust_N"],
            "thrust_actual": info["actual_thrust_N"],
            "motor_sat": bool(info["motor_saturated"]),
            "f_ff_norm_N": float(info["f_ff_norm_N"]),
            "m_ff_norm_Nm": float(info["m_ff_norm_Nm"]),
            "f_ff_pre_norm_N": float(info["f_ff_pre_norm_N"]),
            "m_ff_pre_norm_Nm": float(info["m_ff_pre_norm_Nm"]),
            "f_ff_world": info["f_ff_world"],
            "m_ff_world": info["m_ff_world"],
            "dist_F_world": info["dist_F_world"],
            "dist_M_world": info["dist_M_world"],
            "int_e_norm": float(info["int_e_norm"]),
            "att_int_norm": float(info["att_int_norm"]),
            "dist_F_norm_N": float(info["dist_F_norm_N"]),
            "dist_M_norm_Nm": float(info["dist_M_norm_Nm"]),
            "f_des_norm_N": float(info["f_des_norm_N"]),
            "m_des_norm_Nm": float(info["m_des_norm_Nm"]),
            "alloc_residual": float(info["alloc_residual"]),
            "f_des_world": info["f_des_world"],
            "m_des_body": info["m_des_body"],
            "mix_des": info["mix_des"],
            "cmd_thrust_untrimmed": info["cmd_thrust_untrimmed_N"],
            "rotor_trim": info["rotor_trim_N"],
            "ee": ee.tolist(),
            "ee_speed_m_s": float(np.linalg.norm(ee_vel)),
            "ee_vel": ee_vel.tolist(),
            "min_wall_clearance_m": float(fs["min_arm_wall_distance_m"]),
            "ncon": cd["ncon"],
            "arm_contact": cd["arm_contact"],
            "base_contact": cd["base_contact"],
            "l1_contact": cd["l1_contact"],
            "l2_contact": cd["l2_contact"],
            "max_normal_force_N": cd["max_normal_force_N"],
            "sum_normal_force_N": cd["sum_normal_force_N"],
            "sum_tangent_force_N": cd["sum_tangent_force_N"],
            "max_tangent_force_N": cd["max_tangent_force_N"],
            "contact_points_m": cd["contact_points_m"],
            "contact_dists_m": cd["contact_dists_m"],
            "contact_rows": cd["contact_rows"],
            "sample_sync": "post_step",
            "max_penetration_m": cd["max_penetration_m"],
            "force_penetration_m": float(force_penetration),
            "force_control_latched": bool(force_contact_latched),
            "force_control_started": bool(force_control_started),
            "constraint_norm": float(np.linalg.norm(np.asarray(d.qfrc_constraint, float))),
            "energy_J": _energy(model, d),
        }
        force_meas_prev = float(row["sum_normal_force_N"])
        if row["l2_contact"] and not row["base_contact"] and not row["l1_contact"]:
            force_contact_latched = True
        if force_meas_prev > 0.5 and row["l2_contact"]:
            force_control_started = True
        if "first_sat" not in first and (row["motor_sat"] or row["tau_sat"]):
            first["first_sat"] = float(t[k])
        if "first_motor_sat" not in first and row["motor_sat"]:
            first["first_motor_sat"] = float(t[k])
        if "first_tau_sat" not in first and row["tau_sat"]:
            first["first_tau_sat"] = float(t[k])
        if "first_att_gt10" not in first and base_att > 10.0:
            first["first_att_gt10"] = float(t[k])
        if "first_att_gt15" not in first and base_att > 15.0:
            first["first_att_gt15"] = float(t[k])
        local_safe = bool(not cd["base_contact"]
                          and abs(float(p[1])) <= fl.BASE_Y_MAX
                          and float(fs["min_arm_wall_distance_m"]) >= fl.WALL_CLEAR_MIN
                          and (float(cd["max_normal_force_N"]) <= fl.CONTACT_FORCE_SAFE_MAX
                               if contact_task else True))
        if "first_safety_violation" not in first and not local_safe:
            first["first_safety_violation"] = float(t[k])
        if "first_qvel_exceed" not in first and row["qvel_excess"] > 0.0:
            first["first_qvel_exceed"] = float(t[k])
        if "first_pos_loss" not in first and base_pos_err > LOSS_POS_M:
            first["first_pos_loss"] = float(t[k])
        if "first_att_loss" not in first and base_att > LOSS_ATT_DEG:
            first["first_att_loss"] = float(t[k])
        if "first_contact" not in first and row["ncon"] > 0:
            first["first_contact"] = float(t[k])
            first["contact_speed_m_s"] = row["ee_speed_m_s"]
            if log:
                first["pre_contact_ee_speed_m_s"] = log[-1]["ee_speed_m_s"]
                first["pre_contact_ee"] = log[-1]["ee"]
                first["pre_contact_base_p"] = log[-1]["base_p"]
            first["contact_state"] = {k2: row[k2] for k2 in ("base_p", "q", "ee", "base_v", "base_omega")}
        if "first_any_loss" not in first and (base_pos_err > LOSS_POS_M or base_att > LOSS_ATT_DEG or np.max(np.abs(qd_act)) > LOSS_QVEL):
            first["first_any_loss"] = float(t[k])
        if collect_log:
            log.append(row)

    # Post-process metrics from the same run.
    if log:
        arr = {key: np.array([r[key] for r in log], dtype=float)
               for key in ["base_pos_err_m", "base_att_deg", "joint_track_error_rad",
                           "qvel_excess", "ee_speed_m_s", "max_normal_force_N",
                           "sum_normal_force_N", "max_penetration_m", "constraint_norm", "energy_J"]}
        terminal = max(1, int(round(0.5 / fl.DT)))
        final_ee = np.asarray(log[-1]["ee"], float)
        pos_err_final = float(np.linalg.norm(final_ee - target))
        contact_steps = int(sum(1 for r in log if r["ncon"] > 0))
        contact_duration = contact_steps * fl.DT
        impulse = float(sum(r["sum_normal_force_N"] for r in log) * fl.DT)
        max_contact = float(arr["max_normal_force_N"].max())
        contact_type = ("accidental_base_contact" if any(r["base_contact"] for r in log)
                        else "target_arm_contact" if any(r["arm_contact"] for r in log)
                        else "no_contact")
        max_joint_vel = float(max(np.max(np.abs(np.asarray(r["qd"], float))) for r in log))
        initial_ref_error = float(np.max(np.abs(np.asarray(log[0]["q_des"], float) - np.asarray(log[0]["q"], float))))
        task_error = float(np.sqrt(np.mean(arr["joint_track_error_rad"] ** 2)) if scenario == "fast_arm" else np.max(arr["joint_track_error_rad"]))
        if scenario == "fast_arm":
            task_success = bool(task_error <= 0.12 and arr["base_att_deg"].max() <= 15.0)
        else:
            task_success = bool(pos_err_final <= fl.POS_TOL and max_contact > 0.0)
        effective = bool(pos_err_final <= fl.POS_TOL and contact_duration >= CONTACT_EFFECTIVE_MIN_DURATION_S
                         and max_contact >= CONTACT_EFFECTIVE_MIN_N and not any(r["base_contact"] for r in log))
        max_side = float(max(abs(float(r["base_p"][1])) for r in log))
        min_wall = float(min(float(r["min_wall_clearance_m"]) for r in log))
        safety_ok = bool(not any(r["base_contact"] for r in log) and max_side <= fl.BASE_Y_MAX
                         and (max_contact <= fl.CONTACT_FORCE_SAFE_MAX if contact_task else min_wall >= fl.WALL_CLEAR_MIN))
        flight_stable = bool(arr["base_pos_err_m"].max() <= 0.05 and arr["base_att_deg"].max() <= 10.0)
        sat_fraction = float(np.mean([bool(r["motor_sat"] or r["tau_sat"]) for r in log]))
        thrust_sat_fraction = float(np.mean([bool(r["motor_sat"]) for r in log]))
        tau_sat_fraction = float(np.mean([bool(r["tau_sat"]) for r in log]))
        qvel_exceed_fraction = float(np.mean([r["qvel_excess"] > 0.0 for r in log]))
        summary = {
            "mode": mode, "scenario": scenario, "duration_s": duration, "dt_phys_s": dt_phys,
            "control_dt_s": fl.DT, "arm_mass_kg": arm_mass_kg,
            "joint_freq_hz": joint_freq_hz, "phase_rad": phase,
            "ref_mode": ref_mode, "smooth_ramp_s": smooth_ramp_s,
            "initial_q": log[0]["q"] if log else [], "initial_qd": log[0]["qd"] if log else [],
            "initial_q_des": log[0]["q_des"] if log else [],
            "approach_speed_m_s": approach_speed, "contact_variant": contact_variant,
            "task_success": task_success, "task_error": task_error,
            "pos_error_final_m": pos_err_final,
            "flight_stable": flight_stable, "safety_ok": safety_ok,
            "contact_effective": effective, "contact_steps": contact_steps,
            "contact_type": contact_type,
            "pre_contact_ee_speed_m_s": first.get("pre_contact_ee_speed_m_s"),
            "contact_duration_s": contact_duration, "contact_impulse_Ns": impulse,
            "max_contact_force_N": max_contact,
            "max_penetration_m": float(arr["max_penetration_m"].max()),
            "max_base_pos_error_m": float(arr["base_pos_err_m"].max()),
            "max_base_attitude_deg": float(arr["base_att_deg"].max()),
            "max_joint_velocity_rad_s": max_joint_vel,
            "max_joint_acceleration_rad_s2": float(max(np.max(np.abs(np.asarray(r["qdd"], float))) for r in log)),
            "max_joint_velocity_excess_rad_s": float(arr["qvel_excess"].max()),
            "joint_sat_fraction": tau_sat_fraction,
            "thrust_sat_fraction": thrust_sat_fraction,
            "any_sat_fraction": sat_fraction,
            "qvel_exceed_fraction": qvel_exceed_fraction,
            "initial_reference_error_rad": initial_ref_error,
            "max_ff_norm_N": float(max(r["f_ff_norm_N"] for r in log)),
            "max_ff_norm_Nm": float(max(r["m_ff_norm_Nm"] for r in log)),
            "max_dist_F_norm_N": float(max(r["dist_F_norm_N"] for r in log)),
            "max_dist_M_norm_Nm": float(max(r["dist_M_norm_Nm"] for r in log)),
            "max_alloc_residual": float(max(r["alloc_residual"] for r in log)),
            "mean_alloc_residual": float(np.mean([r["alloc_residual"] for r in log])),
            "max_constraint_norm": float(arr["constraint_norm"].max()),
            "first_events_s": first,
            "max_side_m": max_side, "min_wall_clearance_m": min_wall,
            "contact_safe_positive": bool(contact_task and task_success and safety_ok and contact_steps > 0),
            "control_ms_mean": float(1000.0 * t_comp / n_ctrl),
        }
    else:
        summary = {"mode": mode, "scenario": scenario, "task_success": False}
    if collect_log:
        summary["_log"] = log
    return summary


def reference_metrics(freq_hz: float, phase: float) -> dict[str, Any]:
    w = 2.0 * math.pi * freq_hz
    q0, _, _ = ref_fast_arm(0.0, freq_hz, phase)
    return {
        "amplitude_j1_rad": 0.50, "amplitude_j2_rad": 0.30,
        "phase_rad": phase,
        "max_ref_velocity_rad_s": [0.0, 0.50 * w, 0.30 * w],
        "max_ref_acceleration_rad_s2": [0.0, 0.50 * w * w, 0.30 * w * w],
        "reference_at_t0_rad": q0.tolist(),
        "initial_reference_error_rad": float(np.max(np.abs(q0))),
        "qvel_limit_rad_s": fl.QVEL_MAX,
        "necessary_qvel_violation": bool(max(0.50 * w, 0.30 * w) > fl.QVEL_MAX),
    }
