#!/usr/bin/env python3
"""G0 v3 checks: rotor thrust actuators and free-base joint reaction.

This script adds two checks that were missing in G0 v2:

1. Four MuJoCo `general` thrust actuators, one at each rotor site:
   - first-order lag, dynprm = 0.05 s
   - command range and force range 0..4 N per rotor
   - thrust along body +z at the rotor site
   The parameters are ASSUMED_FOR_REIMPLEMENTATION. The paper does not give
   rotor coefficients, motor saturation or actuator dynamics.

2. Free-base joint reaction:
   - base freejoint, gravity zero, no rotor forces, no wall
   - joint torque source tracks a 0.02 rad step
   - checks total linear/angular momentum and COM conservation
   - compares the free-base joint response with the welded-base response

Outputs: reports/G0_model_validation_v3.json
"""

import json
import math
from pathlib import Path

import mujoco
import numpy as np

import g0_checks as g0


ROOT = Path(__file__).resolve().parent
MODEL_ACT = ROOT / "model" / "underactuated_arm_g0.xml"
MODEL_FREE = ROOT / "model" / "underactuated_arm_freebase_joint.xml"
OUT = ROOT / "reports" / "G0_model_validation_v3.json"

ROTOR_NAMES = ["rotor_act_1", "rotor_act_2", "rotor_act_3", "rotor_act_4"]


def actuator_ids(model):
    return [model.actuator(n).id for n in ROTOR_NAMES]


def actuator_act_adr(model, ids):
    return [int(model.actuator_actadr[i]) for i in ids]


def set_rotor_ctrl(data, cmds, ids):
    for cmd, i in zip(cmds, ids):
        data.ctrl[i] = float(cmd)


def set_rotor_act(data, cmds, adr):
    for cmd, a in zip(cmds, adr):
        data.act[a] = float(cmd)


def rotor_trim(model, data, arm_deg=-90.0):
    g0.reset(model, data, z=1.0, arm_deg=arm_deg)
    base_id = model.body("base").id
    mass = float(sum(model.body_mass))
    total = mass * 9.81
    com_body = np.array(data.subtree_com[base_id]) - np.array(data.xpos[base_id])
    diff = total * float(com_body[0]) / 0.35
    front_pair = (total + diff) / 2.0
    rear_pair = (total - diff) / 2.0
    cmds = [front_pair / 2.0, rear_pair / 2.0, rear_pair / 2.0, front_pair / 2.0]
    return cmds, total, float(com_body[0]), diff


def rotor_actuator_checks():
    model, data = g0.load(MODEL_ACT)
    ids = actuator_ids(model)
    adr = actuator_act_adr(model, ids)
    cmds, total, com_x, diff = rotor_trim(model, data)

    names = [mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_ACTUATOR, i) for i in ids]
    gains = [float(model.actuator_gainprm[i][0]) for i in ids]
    dynprm = [float(model.actuator_dynprm[i][0]) for i in ids]
    ctrlrange = [model.actuator_ctrlrange[i].tolist() for i in ids]
    forcerange = [model.actuator_forcerange[i].tolist() for i in ids]
    gears = [model.actuator_gear[i].tolist() for i in ids]

    # 1) Hover trim, starting with the actuator states already at the trim.
    g0.reset(model, data, z=1.0, arm_deg=-90.0)
    data.ctrl[:] = 0.0
    set_rotor_ctrl(data, cmds, ids)
    set_rotor_act(data, cmds, adr)
    mujoco.mj_forward(model, data)
    z0 = float(data.qpos[2])
    max_xy = 0.0
    max_ang = 0.0
    max_dev = 0.0
    f0 = np.array([data.actuator_force[i] for i in ids], dtype=float)
    log_total = []
    for _ in range(500):
        set_rotor_ctrl(data, cmds, ids)
        mujoco.mj_step(model, data)
        fs = np.array([data.actuator_force[i] for i in ids], dtype=float)
        log_total.append(float(fs.sum()))
        max_dev = max(max_dev, float(np.max(np.abs(fs - np.array(cmds)))))
        max_xy = max(max_xy, float(np.linalg.norm(data.qpos[0:2])))
        max_ang = max(max_ang, float(np.linalg.norm(data.qvel[3:6])))
    fs_final = np.array([data.actuator_force[i] for i in ids], dtype=float)
    hover = {
        "commands_n": [float(x) for x in cmds],
        "initial_forces_n": f0.tolist(),
        "final_forces_n": fs_final.tolist(),
        "final_total_n": float(fs_final.sum()),
        "weight_n": float(total),
        "force_error_max_n": float(max_dev),
        "z_start_m": z0,
        "z_end_m": float(data.qpos[2]),
        "z_drift_m": float(data.qpos[2] - z0),
        "max_horizontal_drift_m": max_xy,
        "max_angular_speed_rad_s": max_ang,
        "final_qacc": np.array(data.qacc).tolist(),
        "final_qacc_linear_norm": float(np.linalg.norm(data.qacc[0:3])),
        "final_qacc_angular_norm": float(np.linalg.norm(data.qacc[3:6])),
        "total_force_min_n": float(min(log_total)),
        "total_force_max_n": float(max(log_total)),
    }

    # 2) First-order step response from zero to 2.0 N.
    cmd_step = 2.0
    g0.reset(model, data, z=1.0, arm_deg=-90.0)
    data.ctrl[:] = 0.0
    set_rotor_act(data, [0.0] * 4, adr)
    set_rotor_ctrl(data, [cmd_step] * 4, ids)
    mujoco.mj_forward(model, data)
    dt = float(model.opt.timestep)
    log_t = []
    log_f = []
    for k in range(500):
        set_rotor_ctrl(data, [cmd_step] * 4, ids)
        mujoco.mj_step(model, data)
        log_t.append((k + 1) * dt)
        log_f.append(float(data.actuator_force[ids[0]]))
    t = np.array(log_t)
    f = np.array(log_f)
    steady = float(np.mean(f[-50:]))
    analytic = cmd_step * (1.0 - np.exp(-t / 0.05))
    rmse = float(np.sqrt(np.mean((f - analytic) ** 2)))
    max_over = float(max(0.0, np.max(f) - cmd_step))
    t63 = float(t[np.argmax(f >= 0.632 * cmd_step)]) if np.any(f >= 0.632 * cmd_step) else float("nan")
    mask = (f > 0.05 * cmd_step) & (f < 0.95 * cmd_step)
    if mask.sum() > 3:
        slope = float(np.polyfit(t[mask], np.log(1.0 - f[mask] / cmd_step), 1)[0])
        tau_fit = float(-1.0 / slope)
    else:
        tau_fit = float("nan")
    rate_max = float(np.max(np.diff(f) / dt))
    step = {
        "command_n": cmd_step,
        "final_force_n": float(f[-1]),
        "steady_force_n": steady,
        "t63_s": t63,
        "tau_fit_s": tau_fit,
        "analytic_rmse_n": rmse,
        "max_overshoot_n": max_over,
        "max_rate_n_per_s": rate_max,
        "time_s": t.tolist(),
        "force_n": f.tolist(),
    }

    # 3) Saturation: command 6 N, output must stop at 4 N.
    g0.reset(model, data, z=1.0, arm_deg=-90.0)
    data.ctrl[:] = 0.0
    set_rotor_act(data, [0.0] * 4, adr)
    set_rotor_ctrl(data, [6.0] * 4, ids)
    mujoco.mj_forward(model, data)
    for _ in range(500):
        set_rotor_ctrl(data, [6.0] * 4, ids)
        mujoco.mj_step(model, data)
    fs_sat = np.array([data.actuator_force[i] for i in ids], dtype=float)
    sat = {
        "command_n": 6.0,
        "final_forces_n": fs_sat.tolist(),
        "max_force_n": float(fs_sat.max()),
        "min_force_n": float(fs_sat.min()),
        "saturated": bool(np.all(fs_sat <= 4.0 + 1e-9) and np.all(fs_sat >= 3.9995)),
    }

    # 4b) Command-to-force sweep showing the 0-4 N limit.
    sweep_levels = [1.0, 2.0, 3.0, 4.0, 4.5, 5.0, 6.0]
    sweep = []
    for level in sweep_levels:
        g0.reset(model, data, z=1.0, arm_deg=-90.0)
        set_rotor_ctrl(data, [level] * 4, ids)
        set_rotor_act(data, [level] * 4, adr)
        for _ in range(int(round(0.3 / model.opt.timestep))):
            mujoco.mj_step(model, data)
        sweep.append({"command_n": level, "final_force_n": float(data.actuator_force[ids[0]])})

    # 4) Differential thrust: roll is +delta on y>0 rotors, -delta on y<0;
    #    pitch is +delta on x>0 rotors, -delta on x<0.
    delta = 0.1
    g0.reset(model, data, z=1.0, arm_deg=-90.0)
    data.ctrl[:] = 0.0
    roll_cmds = [cmds[0] + delta, cmds[1] + delta, cmds[2] - delta, cmds[3] - delta]
    set_rotor_ctrl(data, roll_cmds, ids)
    set_rotor_act(data, roll_cmds, adr)
    mujoco.mj_forward(model, data)
    roll_qacc = np.array(data.qacc).copy()
    roll_qfrc = np.array(data.qfrc_actuator[0:6]).copy()
    roll_forces = np.array([data.actuator_force[i] for i in ids], dtype=float)

    g0.reset(model, data, z=1.0, arm_deg=-90.0)
    data.ctrl[:] = 0.0
    pitch_cmds = [cmds[0] + delta, cmds[1] - delta, cmds[2] - delta, cmds[3] + delta]
    set_rotor_ctrl(data, pitch_cmds, ids)
    set_rotor_act(data, pitch_cmds, adr)
    mujoco.mj_forward(model, data)
    pitch_qacc = np.array(data.qacc).copy()
    pitch_forces = np.array([data.actuator_force[i] for i in ids], dtype=float)

    # 5) Thrust direction under a rotated base: pitch +20 deg.
    g0.reset(model, data, z=1.0, arm_deg=-90.0)
    ang = math.radians(20.0)
    data.qpos[3:7] = [math.cos(ang / 2.0), 0.0, math.sin(ang / 2.0), 0.0]
    mujoco.mj_forward(model, data)
    base_id, sites, _ = g0.rotor_geometry(model, data)
    set_rotor_ctrl(data, cmds, ids)
    set_rotor_act(data, cmds, adr)
    mujoco.mj_forward(model, data)
    R = g0.quat_to_rot(np.array(data.qpos[3:7]))
    expected_force = R @ np.array([0.0, 0.0, total])
    actual_force = np.zeros(3)
    for f, s in zip(cmds, sites):
        actual_force += f * np.array(data.site_xmat[s]).reshape(3, 3)[:, 2]
    tilt = {
        "pitch_deg": 20.0,
        "expected_force_world_n": expected_force.tolist(),
        "actual_force_world_n": actual_force.tolist(),
        "force_error_norm_n": float(np.linalg.norm(actual_force - expected_force)),
        "qfrc_actuator_base_force": np.array(data.qfrc_actuator[0:3]).tolist(),
    }

    return {
        "model": str(MODEL_ACT),
        "nu": int(model.nu),
        "rotor_actuator_ids": ids,
        "rotor_actuator_names": names,
        "actuator_act_adr": adr,
        "gainprm": gains,
        "dynprm_s": dynprm,
        "ctrlrange": ctrlrange,
        "forcerange": forcerange,
        "gear": gears,
        "parameter_status": "ASSUMED_FOR_REIMPLEMENTATION",
        "hover_trim": hover,
        "step_response": step,
        "saturation": sat,
        "saturation_sweep": sweep,
        "roll_delta_n": delta,
        "roll_forces_n": roll_forces.tolist(),
        "roll_qacc": roll_qacc.tolist(),
        "roll_qacc_x": float(roll_qacc[3]),
        "roll_qfrc_base": roll_qfrc.tolist(),
        "pitch_forces_n": pitch_forces.tolist(),
        "pitch_qacc_y": float(pitch_qacc[4]),
        "tilted_wrench": tilt,
    }


def body_momentum(model, data, base_id):
    """Total linear and angular momentum about the whole-system COM."""
    com = np.array(data.subtree_com[base_id])
    mass_total = float(sum(model.body_mass))
    P = np.zeros(3)
    L = np.zeros(3)
    for b in range(1, model.nbody):
        m = float(model.body_mass[b])
        if m <= 0.0:
            continue
        r = np.array(data.xipos[b]) - com
        v = np.array(data.cvel[b][3:6])
        w = np.array(data.cvel[b][0:3])
        R = np.array(data.xmat[b]).reshape(3, 3)
        I = R @ np.diag(np.array(model.body_inertia[b])) @ R.T
        P += m * v
        L += m * np.cross(r, v) + I @ w
    return P, L, com, mass_total


def freebase_joint_checks():
    model, data = g0.load(MODEL_FREE)
    base_id = model.body("base").id
    arm_id = model.body("arm").id
    kp = 400.0
    kd = 30.0
    cmd = 0.02
    dt = float(model.opt.timestep)
    n = int(1.0 / dt)

    ipos = np.array(model.body_ipos[arm_id])
    inertia_com = np.array(model.body_inertia[arm_id])
    I_joint = float(inertia_com[1] + model.body_mass[arm_id] * (ipos[0] ** 2 + ipos[2] ** 2))

    g0.reset(model, data, z=1.0, arm_deg=0.0)
    data.ctrl[:] = 0.0
    mujoco.mj_forward(model, data)
    P0, L0, com0, mass_total = body_momentum(model, data, base_id)

    log_t = []
    log_eta = []
    log_eta_dot = []
    log_tau = []
    log_pitch = []
    log_base_pos = []
    log_P = []
    log_L = []
    log_com = []
    for k in range(n):
        eta = float(data.qpos[7])
        eta_dot = float(data.qvel[6])
        tau = I_joint * (kp * (cmd - eta) - kd * eta_dot)
        tau = float(np.clip(tau, -2.0, 2.0))
        data.ctrl[0] = tau
        mujoco.mj_step(model, data)
        R = np.array(data.xmat[base_id]).reshape(3, 3)
        pitch = math.atan2(-R[2, 0], R[0, 0])
        P, L, com, _ = body_momentum(model, data, base_id)
        log_t.append(k * dt)
        log_eta.append(float(data.qpos[7]))
        log_eta_dot.append(float(data.qvel[6]))
        log_tau.append(tau)
        log_pitch.append(pitch)
        log_base_pos.append(np.array(data.qpos[0:3]).tolist())
        log_P.append(P.tolist())
        log_L.append(L.tolist())
        log_com.append(com.tolist())

    t = np.array(log_t)
    eta = np.array(log_eta)
    eta_dot = np.array(log_eta_dot)
    tau = np.array(log_tau)
    pitch = np.array(log_pitch)
    P = np.array(log_P)
    L = np.array(log_L)
    com = np.array(log_com)
    com_drift = np.linalg.norm(com - com0, axis=1)
    P_norm = np.linalg.norm(P, axis=1)
    L_norm = np.linalg.norm(L, axis=1)
    com_vel = np.gradient(com, dt, axis=0)
    P_com = mass_total * com_vel
    P_com_norm = np.linalg.norm(P_com, axis=1)

    fixed = g0.joint_checks()
    fixed_final = float(fixed["final_eta_rad"])

    return {
        "model": str(MODEL_FREE),
        "gravity": np.array(model.opt.gravity).tolist(),
        "nq": int(model.nq),
        "nv": int(model.nv),
        "njnt": int(model.njnt),
        "kp": kp,
        "kd": kd,
        "joint_inertia_kg_m2": I_joint,
        "cmd_rad": cmd,
        "fixed_base_reference_final_rad": fixed_final,
        "final_eta_rad": float(eta[-1]),
        "final_eta_dot_rad_s": float(eta_dot[-1]),
        "final_eta_error_rad": float(eta[-1] - cmd),
        "overshoot_rad": float(eta.max() - cmd),
        "final_base_pitch_rad": float(pitch[-1]),
        "final_base_pitch_deg": float(math.degrees(pitch[-1])),
        "base_pitch_min_deg": float(math.degrees(pitch.min())),
        "base_pitch_max_deg": float(math.degrees(pitch.max())),
        "max_abs_tau_nm": float(np.max(np.abs(tau))),
        "max_abs_eta_dot_rad_s": float(np.max(np.abs(eta_dot))),
        "initial_linear_momentum": P0.tolist(),
        "initial_angular_momentum": L0.tolist(),
        "max_linear_momentum_norm": float(np.max(P_norm)),
        "final_linear_momentum_norm": float(P_norm[-1]),
        "max_angular_momentum_norm": float(np.max(L_norm)),
        "final_angular_momentum_norm": float(L_norm[-1]),
        "max_com_velocity_m_per_s": float(np.max(np.linalg.norm(com_vel, axis=1))),
        "max_com_momentum_norm": float(np.max(P_com_norm)),
        "final_com_momentum_norm": float(P_com_norm[-1]),
        "max_com_drift_m": float(np.max(com_drift)),
        "final_com_drift_m": float(com_drift[-1]),
        "time_s": t.tolist(),
        "eta_rad": eta.tolist(),
        "base_pitch_rad": pitch.tolist(),
        "linear_momentum_norm": P_norm.tolist(),
        "angular_momentum_norm": L_norm.tolist(),
    }


def main():
    rotor = rotor_actuator_checks()
    freebase = freebase_joint_checks()
    report = {
        "classification": "G0_MODEL_CHECKS_V3",
        "note": "Rotor actuator and free-base joint reaction checks. Rotor parameters are synthetic, not paper values. G0 remains ADVANCED_PARTIAL because paper CAD inertia, rotor coefficients and contact calibration are still missing.",
        "rotor_actuator": rotor,
        "freebase_joint": freebase,
        "status": "G0_ADVANCED_PARTIAL",
    }
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(json.dumps({
        "out": str(OUT),
        "status": report["status"],
        "hover_total_n": rotor["hover_trim"]["final_total_n"],
        "hover_weight_n": rotor["hover_trim"]["weight_n"],
        "hover_z_drift_m": rotor["hover_trim"]["z_drift_m"],
        "hover_qacc_linear": rotor["hover_trim"]["final_qacc_linear_norm"],
        "step_t63_s": rotor["step_response"]["t63_s"],
        "step_tau_fit_s": rotor["step_response"]["tau_fit_s"],
        "step_rmse_n": rotor["step_response"]["analytic_rmse_n"],
        "sat_force_n": rotor["saturation"]["max_force_n"],
        "sat_ok": rotor["saturation"]["saturated"],
        "freebase_final_eta": freebase["final_eta_rad"],
        "freebase_base_pitch_deg": freebase["final_base_pitch_deg"],
        "freebase_P_max": freebase["max_linear_momentum_norm"],
        "freebase_L_max": freebase["max_angular_momentum_norm"],
        "freebase_com_momentum_max": freebase["max_com_momentum_norm"],
        "freebase_com_drift_m": freebase["max_com_drift_m"],
    }, indent=2))


if __name__ == "__main__":
    main()
