#!/usr/bin/env python3
"""Stage 4.1 P0-P3 consistency audit. Read-only w.r.t. Stage 3/4 sources.
P0: joint PD gain unit / torque vs acceleration interpretation.
P1: paired single-solve interface check, Stage 3 vs Stage 4.
P2: continuous-time qacc check M6/M7 vs MuJoCo at identical state and generalized force.
P3: fair open-loop prediction check with aligned rotor actuator initial state.
"""
import json
import math
import time
from pathlib import Path

import casadi as ca
import mujoco
import numpy as np

import stage3_common as c
import stage3_nmpc as n
import stage4_nmpc as s4

OUT = Path('/mnt/c/Users/Administrator/Documents/ChatGPT/青苗计划/FixedRotorArm/R2')
RESULTS = []


def att_deg(q):
    return math.degrees(2 * math.acos(min(1.0, max(0.0, abs(float(q[0]))))))


def arm_motor(model):
    return model.actuator('arm_motor').id


def setup_hover(arm_deg=-90.0):
    model, data = c.load(c.MODEL_STAGE3)
    c.reset(model, data, z=1.0, arm_deg=arm_deg)
    f_hover, _, _ = c.hover_forces(model, data)
    aids = c.rotor_ids(model)
    for i, aid in enumerate(aids):
        data.ctrl[aid] = f_hover[i]
        aa = int(model.actuator_actadr[aid])
        if aa >= 0:
            data.act[aa] = f_hover[i]
    data.ctrl[arm_motor(model)] = 0.0
    mujoco.mj_forward(model, data)
    return model, data, aids, f_hover


def p0_arm_gain():
    rows = []
    for eta_deg in (-90.0, 0.0, 30.0):
        model, data, aids, f_hover = setup_hover(eta_deg)
        M = np.zeros((model.nv, model.nv))
        mujoco.mj_fullM(model, M, data.qM)
        I_eta = float(M[6, 6])
        eta = math.radians(eta_deg)
        eta_cmd = eta + math.radians(5.0)
        # implementation as written: kp interpreted as N*m/rad
        tau_as_torque = n.ARM_KP * (eta_cmd - eta) - n.ARM_KD * 0.0
        tau_clip = float(np.clip(tau_as_torque, -n.ARM_TAU_MAX, n.ARM_TAU_MAX))
        data.qvel[:] = 0.0
        data.qpos[7] = eta
        data.ctrl[arm_motor(model)] = tau_clip
        mujoco.mj_forward(model, data)
        qacc_torque = float(data.qacc[6])
        act_torque = float(data.actuator_force[arm_motor(model)])
        # interpretation: kp is desired angular acceleration gain (1/s^2)
        desired_acc = n.ARM_KP * (eta_cmd - eta) - n.ARM_KD * 0.0
        tau_for_desired_acc = I_eta * desired_acc
        tau_for_desired_acc_clip = float(np.clip(tau_for_desired_acc, -n.ARM_TAU_MAX, n.ARM_TAU_MAX))
        data.ctrl[arm_motor(model)] = tau_for_desired_acc_clip
        mujoco.mj_forward(model, data)
        qacc_for_desired_acc = float(data.qacc[6])
        rows.append({
            'eta_deg': eta_deg,
            'I_eta_kg_m2': I_eta,
            'tau_command_nm': tau_clip,
            'motor_actual_torque_nm': act_torque,
            'qacc_with_torque_gain_rad_s2': qacc_torque,
            'qacc_with_torque_gain_minus_gravity_rad_s2': qacc_torque,
            'interpretation_A_desired_acc_rad_s2': desired_acc,
            'interpretation_A_torque_needed_nm': tau_for_desired_acc,
            'interpretation_A_torque_clipped_nm': tau_for_desired_acc_clip,
            'qacc_with_desired_acc_torque_rad_s2': qacc_for_desired_acc,
            'torque_ratio_to_desired_acc': tau_clip / tau_for_desired_acc if abs(tau_for_desired_acc) > 1e-12 else None,
            'qacc_ratio': qacc_torque / desired_acc if abs(desired_acc) > 1e-12 else None,
        })
    return rows


def p1_single_solve():
    model, data, aids, f_hover = setup_hover(-90.0)
    x0 = n.qpos_to_state(data)
    p_ref = np.array([0.0, 0.05, 1.0])
    eta_ref = math.radians(-90.0)
    # Stage 3 point-mass NMPC
    m3 = n.NMPC(use_ee=True)
    r3 = m3.solve(x0, p_ref, eta_ref, None)
    X3 = r3['X']
    U3 = r3['U']
    a3 = (X3[3:6, 1] - X3[3:6, 0]) / n.DT
    # Stage 4 M6 NMPC
    m4 = s4.NMPC4(use_ee=True)
    M6, b6, m13 = s4.state_mats(model, data)
    r4 = m4.solve(x0, p_ref, np.array([1.0, 0, 0, 0]), eta_ref, 0.0, 0.0, 0.0,
                  f_hover, M6, b6, m13, None)
    rows = {
        'x0': x0.tolist(),
        'p_ref': p_ref.tolist(), 'eta_ref': eta_ref,
        'stage3': {
            'ok': r3['ok'], 'status': r3['status'], 'cost': r3['cost'],
            'u0': U3[:, 0].tolist(), 'a0': a3.tolist(),
            'x1_p': X3[0:3, 1].tolist(), 'x1_v': X3[3:6, 1].tolist(),
            'x1_eta': float(X3[13, 1]), 'x1_eta_dot': float(X3[14, 1]),
            'pred_y_gain': float(X3[1, 1] - x0[1]),
        },
        'stage4': {
            'ok': r4['ok'], 'status': r4['status'], 'cost': r4['cost'],
            'u0': r4['U'][:, 0].tolist(), 'a0': r4['a_mpc'].tolist(),
            'alpha0': r4['alpha_mpc'].tolist(), 'eta_ddot0': r4['eta_ddot_mpc'],
            'x1_p': r4['X'][0:3, 1].tolist(), 'x1_v': r4['X'][3:6, 1].tolist(),
            'x1_eta': float(r4['X'][13, 1]), 'x1_eta_dot': float(r4['X'][14, 1]),
            'pred_y_gain': float(r4['X'][1, 1] - x0[1]),
            'u4_bound_violation': float(max(0.0, abs(r4['U'][4, 0]) - math.radians(5.0))),
        },
        'stage4_u4_feasible_range_deg': [-5.0, 5.0],
        'stage3_u4_feasible_range_deg': [-120.0, 120.0],
        'u0_sum_force_stage4': float(np.sum(r4['U'][0:4, 0])),
        'u0_sum_force_stage3': float(np.sum(U3[0:4, 0])),
        'hover_sum_force': float(np.sum(f_hover)),
    }
    return rows


def p2_continuous():
    cases = []
    for case in ('hover', 'lateral_diff', 'arm_step'):
        model, data, aids, f_hover = setup_hover(-90.0)
        data.qvel[:] = 0.0
        if case == 'lateral_diff':
            data.ctrl[aids[0]] = 2.30
            data.ctrl[aids[1]] = 1.95
            data.ctrl[aids[2]] = 1.95
            data.ctrl[aids[3]] = 2.30
        elif case == 'arm_step':
            data.ctrl[arm_motor(model)] = float(np.clip(n.ARM_KP * math.radians(5.0), -n.ARM_TAU_MAX, n.ARM_TAU_MAX))
        # make the actuator internal state agree with the commanded target,
        # otherwise the first-order actuator holds the previous hover force
        for i, aid in enumerate(aids):
            aa = int(model.actuator_actadr[aid])
            if aa >= 0:
                data.act[aa] = float(data.ctrl[aid])
        mujoco.mj_forward(model, data)
        f_act = np.array([data.actuator_force[a] for a in aids])
        R = c.quat_to_rot(data.qpos[3:7])
        fz = float(np.sum(f_act))
        tau_body = n.H_BODY4[1:4, :] @ f_act
        thrust_w = R @ np.array([0.0, 0.0, fz])
        tau_arm = float(data.actuator_force[arm_motor(model)])
        M = np.zeros((model.nv, model.nv))
        mujoco.mj_fullM(model, M, data.qM)
        b = np.array(data.qfrc_bias).copy()
        # qacc from MuJoCo at exactly this state/force
        qacc_mj = np.array(data.qacc).copy()
        # M7 block inverse with same generalized force
        gen7 = np.array([*thrust_w, *tau_body, tau_arm])
        qacc7 = np.linalg.solve(M, gen7 - b)
        # M6 block with eta_ddot taken from MuJoCo joint acceleration
        M6 = M[0:6, 0:6]
        m13 = M[0:6, 6]
        b6 = b[0:6]
        gen6 = np.array([*thrust_w, *tau_body])
        qacc6 = np.linalg.solve(M6, gen6 - b6 - m13 * qacc_mj[6])
        cases.append({
            'case': case,
            'qacc_mujoco': qacc_mj.tolist(),
            'qacc_m7': qacc7.tolist(),
            'qacc_m6_with_mj_eta_ddot': qacc6.tolist(),
            'err_m7_base_norm': float(np.linalg.norm(qacc7[0:3] - qacc_mj[0:3])),
            'err_m7_ang_norm': float(np.linalg.norm(qacc7[3:6] - qacc_mj[3:6])),
            'err_m7_joint': float(qacc7[6] - qacc_mj[6]),
            'err_m6_base_norm': float(np.linalg.norm(qacc6[0:3] - qacc_mj[0:3])),
            'err_m6_ang_norm': float(np.linalg.norm(qacc6[3:6] - qacc_mj[3:6])),
            'torque_arm_nm': tau_arm,
            'M66': float(M[6, 6]),
        })
    return cases


def predictor_step(x, f, u, M, b, m13, eta_cmd, use_m7):
    """One RK4 step with frozen M/b during the step (same as NMPC)."""
    def deriv(xx, ff):
        p = xx[0:3]; v = xx[3:6]; q = xx[6:10]; om = xx[10:13]; eta = xx[13]; etad = xx[14]
        R = c.quat_to_rot(q)
        fz = float(np.sum(ff))
        thrust_w = R @ np.array([0.0, 0.0, fz])
        tau_b = n.H_BODY4[1:4, :] @ ff
        if use_m7:
            tau_arm = float(np.clip(n.ARM_KP * (eta_cmd - eta) - n.ARM_KD * etad,
                                    -n.ARM_TAU_MAX, n.ARM_TAU_MAX))
            gen = np.array([*thrust_w, *tau_b, tau_arm])
            acc = np.linalg.solve(M, gen - b)
            a, alpha, eta_dd = acc[0:3], acc[3:6], float(acc[6])
        else:
            eta_dd = n.ARM_KP * (eta_cmd - eta) - n.ARM_KD * etad
            M6 = M[0:6, 0:6]; b6 = b[0:6]; m13 = M[0:6, 6]
            gen6 = np.array([*thrust_w, *tau_b])
            acc6 = np.linalg.solve(M6, gen6 - b6 - m13 * eta_dd)
            a, alpha = acc6[0:3], acc6[3:6]
        B = np.array([
            [-q[1], -q[2], -q[3]],
            [q[0], -q[3], q[2]],
            [q[3], q[0], -q[1]],
            [-q[2], q[1], q[0]],
        ])
        qdot = 0.5 * (B @ om)
        return np.array([*v, *a, *qdot, *alpha, etad, eta_dd])
    dt = 0.05
    k1 = deriv(x, f)
    k2 = deriv(x + dt / 2 * k1, f)
    k3 = deriv(x + dt / 2 * k2, f)
    k4 = deriv(x + dt * k3, f)
    return x + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)


def p3_fair_prediction():
    rows = []
    for mode in ('hover_aligned', 'cold_start'):
        for nsteps in (1, 20):
            model, data, aids, f_hover = setup_hover(-90.0)
            # force actuator state and ctrl to the same initial condition
            init_f = f_hover if mode == 'hover_aligned' else np.zeros(4)
            for i, aid in enumerate(aids):
                data.ctrl[aid] = init_f[i]
                aa = int(model.actuator_actadr[aid])
                if aa >= 0:
                    data.act[aa] = init_f[i]
            data.ctrl[arm_motor(model)] = 0.0
            mujoco.mj_forward(model, data)
            f0 = np.array([data.actuator_force[a] for a in aids])
            x = np.array(n.qpos_to_state(data)).copy()
            M = np.zeros((model.nv, model.nv))
            mujoco.mj_fullM(model, M, data.qM)
            b = np.array(data.qfrc_bias).copy()
            fpred = f0.copy()
            u = f_hover.copy()
            # redo cleanly for both M6 and M7 with same f sequence
            results = {}
            for use_m7 in (False, True):
                xx = x.copy(); ff = f0.copy()
                for _ in range(nsteps):
                    xx = predictor_step(xx, ff, u, M, b, M[0:6, 6], float(xx[13]), use_m7)
                    ff = ff + s4.ALPHA_LAG * (u - ff)
                results['m7' if use_m7 else 'm6'] = xx
            # MuJoCo open loop with identical ctrl sequence and initial act
            model2, data2, aids2, _ = setup_hover(-90.0)
            for i, aid in enumerate(aids2):
                data2.ctrl[aid] = init_f[i]
                aa = int(model2.actuator_actadr[aid])
                if aa >= 0:
                    data2.act[aa] = init_f[i]
            data2.ctrl[arm_motor(model2)] = 0.0
            mujoco.mj_forward(model2, data2)
            for _ in range(nsteps):
                for i, aid in enumerate(aids2):
                    data2.ctrl[aid] = u[i]
                data2.ctrl[arm_motor(model2)] = 0.0
                for _ in range(int(round(0.05 / model2.opt.timestep))):
                    mujoco.mj_step(model2, data2)
            xm = n.qpos_to_state(data2)
            row = {'mode': mode, 'steps': nsteps, 'initial_f': f0.tolist(),
                   'final_f_pred': ff.tolist(),
                   'final_f_mujoco': np.array([data2.actuator_force[a] for a in aids2]).tolist()}
            for key, xx in results.items():
                row[key + '_pos_err_m'] = float(np.linalg.norm(xx[0:3] - xm[0:3]))
                row[key + '_att_err_deg'] = abs(att_deg(xx[6:10]) - att_deg(xm[6:10]))
                row[key + '_eta_err_rad'] = abs(float(xx[13] - xm[13]))
                row[key + '_state_err_norm'] = float(np.linalg.norm(xx - xm))
                row[key + '_final_p'] = xx[0:3].tolist()
            row['mujoco_final_p'] = xm[0:3].tolist()
            rows.append(row)
    return rows


if __name__ == '__main__':
    t0 = time.perf_counter()
    audit = {
        'P0_arm_gain': p0_arm_gain(),
        'P1_single_solve': p1_single_solve(),
        'P2_continuous': p2_continuous(),
        'P3_fair_prediction': p3_fair_prediction(),
        'wall_time_s': time.perf_counter() - t0,
        'labels': ['INDEPENDENT_PAPER_REIMPLEMENTATION', 'AUDIT_ONLY', 'PAPER_FIDELITY_LIMITED'],
    }
    with (OUT / 'R2_STAGE41_CONSISTENCY_AUDIT.json').open('w', encoding='utf-8') as f:
        json.dump(audit, f, indent=2)
    print(json.dumps(audit, indent=2))
