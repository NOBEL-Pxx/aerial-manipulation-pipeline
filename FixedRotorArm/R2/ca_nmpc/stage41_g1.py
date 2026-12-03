import csv
import json
import math
import pickle
import time
from pathlib import Path

import mujoco
import numpy as np

import stage3_common as c
import stage3_nmpc as n
import stage3_closed_loop as cl
import stage3_g2 as g2
import stage41_nmpc as s4

OUT = c.ROOT / 'runs' / 'stage41'
OUT.mkdir(parents=True, exist_ok=True)


def qref_identity():
    return np.array([1.0, 0.0, 0.0, 0.0])


def minjerk(t, t0, t1):
    if t <= t0:
        return 0.0
    if t >= t1:
        return 1.0
    s = (t - t0) / (t1 - t0)
    return s * s * s * (10 - 15 * s + 6 * s * s)


def plan_ref4(case, t):
    if case == 'G1-A':
        return np.array([0.0, 0.0, 1.0]), math.radians(-90.0)
    if case == 'G1-B':
        return np.array([0.0, 0.10 * minjerk(t, 1.0, 2.2), 1.0]), math.radians(-90.0)
    if case == 'G1-C':
        return np.array([0.0, 0.02 * minjerk(t, 0.0, 0.8), 1.0]), math.radians(-90.0 + 30.0 * minjerk(t, 1.0, 2.2))
    if case == 'G1-D':
        # G2 front reference, capped 1 mm before the 1 cm tool-radius contact plane.
        x = g2.base_ref(t)
        x = min(x, 0.0340)
        return np.array([x, 0.0, 1.0]), 0.0
    raise ValueError(case)


def reset_arm(case):
    return 0.0 if case == 'G1-D' else -90.0


def run_case(case, duration, use_ee=True):
    model, data = c.load(c.MODEL_STAGE3)
    c.reset(model, data, z=1.0, arm_deg=reset_arm(case))
    f_hover, _, _ = c.hover_forces(model, data)
    aids = c.rotor_ids(model)
    for i, aid in enumerate(aids):
        data.ctrl[aid] = f_hover[i]
        aa = int(model.actuator_actadr[aid])
        if aa >= 0:
            data.act[aa] = f_hover[i]
    mujoco.mj_forward(model, data)
    indi = cl.INDI()
    indi.reset(data)
    mpc = s4.NMPC4(use_ee=use_ee)
    logs = []
    prev = None
    last = None
    tau_arm = 0.0
    nsolve = 0
    fail_solves = 0
    t0 = time.perf_counter()
    nsteps = int(round(duration * 1000))
    for k in range(nsteps):
        t = k * 0.001
        if k % 10 == 0:
            p_ref, eta_ref = plan_ref4(case, t)
            qref = qref_identity()
            x0 = n.qpos_to_state(data)
            f_meas = np.array([data.actuator_force[a] for a in aids])
            M6, b6, m13 = s4.state_mats(model, data)
            r = mpc.solve(x0, p_ref, qref, eta_ref, 0.0, 0.0, 0.0, f_meas,
                          M6, b6, m13, prev)
            nsolve += 1
            if not r['ok']:
                fail_solves += 1
            prev = (r['X'], r['U'], r['F'])
            last = {
                'ok': r['ok'], 'status': r['status'], 'solve_time': r['solve_time'],
                'iters': r['iters'], 'u0': r['U'][:, 0], 'a_mpc': r['a_mpc'],
                'alpha_mpc': r['alpha_mpc'], 'eta_ddot_mpc': r['eta_ddot_mpc'],
                'f_res': float(np.max(np.abs(r['F'][:, 0] - f_meas))),
                'X': r['X'], 'U': r['U'], 'F': r['F'],
            }
            if k % 1000 == 0:
                print(f'[{case}] t={t:.2f} x={data.qpos[0]:+.4f} z={data.qpos[2]:.4f} '
                      f'att={math.degrees(2*math.acos(min(1,abs(data.qpos[3])))):.2f} '
                      f'ok={r["ok"]} solve={r["solve_time"]:.2f} it={r["iters"]}', flush=True)
        if k % 2 == 0:
            p_ref, eta_ref = plan_ref4(case, t)
            f_cmd, ilog = indi.step(model, data, last, eta_ref, t)
            for i, aid in enumerate(aids):
                data.ctrl[aid] = float(f_cmd[i])
            # Stage 4.1: joint torque from full inverse dynamics, including
            # the base-joint coupling. kp is an acceleration gain, not a
            # torque gain. eta_des is the NMPC's own joint acceleration.
            eta_des = float(last['eta_ddot_mpc']) if last is not None else 0.0
            Mfull = np.zeros((model.nv, model.nv))
            mujoco.mj_fullM(model, Mfull, data.qM)
            bfull = np.array(data.qfrc_bias).copy()
            f_act = np.array([data.actuator_force[a] for a in aids])
            R = c.quat_to_rot(data.qpos[3:7])
            thrust_w = R @ np.array([0.0, 0.0, float(np.sum(f_act))])
            body_tau = n.H_BODY4[1:4, :] @ f_act
            gen6 = np.array([*thrust_w, *body_tau])
            a_b = np.linalg.solve(
                Mfull[0:6, 0:6],
                gen6 - bfull[0:6] - Mfull[0:6, 6] * eta_des)
            tau_arm = float(np.clip(
                bfull[6] + Mfull[6, 0:6] @ a_b + Mfull[6, 6] * eta_des,
                -n.ARM_TAU_MAX, n.ARM_TAU_MAX))
            data.ctrl[model.actuator('arm_motor').id] = tau_arm
        mujoco.mj_step(model, data)
        if k % 2 == 0:
            p_ref, eta_ref = plan_ref4(case, t + 0.001)
            R = c.quat_to_rot(data.qpos[3:7])
            pe = np.array(data.qpos[0:3]) + R @ np.array(
                [0.05 + 0.205 * math.cos(data.qpos[7]), 0.0,
                 -0.205 * math.sin(data.qpos[7])])
            pe_ref = p_ref + np.array(
                [0.05 + 0.205 * math.cos(eta_ref), 0.0, -0.205 * math.sin(eta_ref)])
            log = {
                'case': case, 't': t + 0.001, 'p_ref': p_ref.copy(), 'eta_ref': eta_ref,
                'p': np.array(data.qpos[0:3]).copy(), 'v': np.array(data.qvel[0:3]).copy(),
                'q': np.array(data.qpos[3:7]).copy(), 'omega': np.array(data.qvel[3:6]).copy(),
                'pe': pe, 'pe_ref': pe_ref,
                'eta': float(data.qpos[7]), 'eta_dot': float(data.qvel[6]),
                'nmpc_ok': last['ok'], 'nmpc_status': last['status'],
                'nmpc_solve_time': last['solve_time'], 'nmpc_iters': last['iters'],
                'u0': last['u0'].copy(), 'a_mpc': last['a_mpc'].copy(),
                'alpha_mpc': last['alpha_mpc'].copy(),
                'eta_ddot_mpc': last['eta_ddot_mpc'],
                'f_res': last['f_res'],
                'arm_tau': tau_arm,
                **ilog,
            }
            logs.append(log)

    tarr = np.array([x['t'] for x in logs])
    p = np.array([x['p'] for x in logs])
    p_ref = np.array([x['p_ref'] for x in logs])
    pe = np.array([x['pe'] for x in logs])
    pe_ref = np.array([x['pe_ref'] for x in logs])
    q = np.array([x['q'] for x in logs])
    eta = np.array([x['eta'] for x in logs])
    eta_ref = np.array([x['eta_ref'] for x in logs])
    f_act = np.array([x['f_actual'] for x in logs])
    sat = np.array([x['motor_saturation'] for x in logs])
    ok = np.array([x['nmpc_ok'] for x in logs])
    alloc = np.array([np.linalg.norm(x['allocation_residual']) for x in logs])
    pos_err = np.linalg.norm(p - p_ref, axis=1)
    pe_err = np.linalg.norm(pe - pe_ref, axis=1)
    att = 2 * np.arccos(np.clip(np.abs(q[:, 0]), 0.0, 1.0))
    joint_err = np.abs(eta - eta_ref)
    tail = tarr >= duration - 0.7
    max_pos = float(pos_err.max())
    final_pos = float(pos_err[-1])
    tail_rms = float(np.sqrt(np.mean(pos_err[tail] ** 2)))
    max_att = float(np.degrees(att.max()))
    final_joint = float(joint_err[-1])
    max_f = float(f_act.max())
    sat_n = int(np.sum(sat))
    fail_n = int(np.sum(~ok))
    alloc_max = float(alloc.max())
    finite = bool(np.all(np.isfinite(p)) and np.all(np.isfinite(q)) and np.all(np.isfinite(f_act)))
    thresholds = {
        'max_pos_err_m': 0.10 if case in ('G1-A', 'G1-D') else 0.12,
        'final_pos_err_m': 0.05 if case in ('G1-A', 'G1-D') else 0.08,
        'max_att_deg': 12.0,
        'final_joint_err_rad': 0.12 if case == 'G1-C' else 0.10,
        'max_rotor_force_n': 4.0,
        'nmpc_fail_pct': 5.0,
        'alloc_residual': 0.05,
    }
    fail_pct = 100.0 * fail_solves / max(1, nsolve)
    passed = bool(
        max_pos <= thresholds['max_pos_err_m'] and final_pos <= thresholds['final_pos_err_m']
        and max_att <= thresholds['max_att_deg'] and final_joint <= thresholds['final_joint_err_rad']
        and max_f <= thresholds['max_rotor_force_n'] and fail_pct < thresholds['nmpc_fail_pct']
        and alloc_max <= thresholds['alloc_residual'] and finite)
    summary = {
        'case': case, 'duration_s': duration, 'pass': passed,
        'max_pos_err_m': max_pos, 'final_pos_err_m': final_pos,
        'tail_pos_rmse_m': tail_rms, 'max_att_deg': max_att,
        'final_joint_err_rad': final_joint, 'max_rotor_force_n': max_f,
        'rotor_channel_saturation_samples': sat_n,
        'nmpc_solves': nsolve, 'nmpc_fail_solves': fail_solves,
        'nmpc_fail_pct': fail_pct, 'alloc_residual_max': alloc_max,
        'nmpc_calls': nsolve, 'control_samples_500hz': int(len(ok)), 'all_finite': finite,
        'final_p': p[-1].tolist(), 'final_eta_deg': float(np.degrees(eta[-1])),
        'max_pe_err_m': float(pe_err.max()), 'final_pe_err_m': float(pe_err[-1]),
        'wall_time_s': time.perf_counter() - t0,
        'thresholds': thresholds,
        'label': 'STAGE4_REPAIR_FULL_EE_COST' if use_ee else 'STAGE4_REPAIR_EE_OFF',
    }
    with (OUT / f'{case}.pkl').open('wb') as f:
        pickle.dump({'logs': logs, 'summary': summary}, f)
    with (OUT / f'{case}.json').open('w', encoding='utf-8') as f:
        json.dump(summary, f, indent=2)
    print(json.dumps(summary, indent=2))
    return summary


if __name__ == '__main__':
    import sys
    case = sys.argv[1] if len(sys.argv) > 1 else 'G1-A'
    dur = float(sys.argv[2]) if len(sys.argv) > 2 else (10.0 if case == 'G1-D' else 3.0)
    run_case(case, dur, use_ee=True)
