import csv, json, math, os
import numpy as np, mujoco
import stage3_common as c, stage3_nmpc as n
import stage41_nmpc as s41
from stage3_closed_loop import INDI

ROOT = '/mnt/c/Users/Administrator/Documents/ChatGPT/青苗计划/FixedRotorArm/R2'
OUT = ROOT
TSTEP = 0.001
P_REF = np.array([0.0, 0.05, 1.0])
ETA_REF = math.radians(-90.0)


def model_setup(path=None, z=1.0, arm_deg=-90.0):
    m, d = c.load(path if path is not None else c.MODEL_STAGE3)
    c.reset(m, d, z=z, arm_deg=arm_deg)
    fh, _, _ = c.hover_forces(m, d)
    aids = c.rotor_ids(m)
    adr = []
    for i, a in enumerate(aids):
        d.ctrl[a] = fh[i]
        if m.actuator_actadr[a] >= 0:
            d.act[m.actuator_actadr[a]] = fh[i]
        adr.append(int(m.actuator_actadr[a]))
    d.ctrl[m.actuator('arm_motor').id] = 0.0
    mujoco.mj_forward(m, d)
    return m, d, aids, fh, adr


def inverse_arm_tau(m, d, eta_dd_des, f_act):
    M = np.zeros((m.nv, m.nv)); mujoco.mj_fullM(m, M, d.qM)
    b = np.array(d.qfrc_bias).copy()
    R = c.quat_to_rot(d.qpos[3:7])
    thrust = R @ np.array([0.0, 0.0, float(np.sum(f_act))])
    body_tau = n.H_BODY4[1:4, :] @ f_act
    gen6 = np.array([*thrust, *body_tau])
    a_b = np.linalg.solve(M[0:6, 0:6], gen6 - b[0:6] - M[0:6, 6] * eta_dd_des)
    tau = b[6] + M[6, 0:6] @ a_b + M[6, 6] * eta_dd_des
    return float(np.clip(tau, -n.ARM_TAU_MAX, n.ARM_TAU_MAX))


def solve_nmpc(m, d):
    x0 = n.qpos_to_state(d)
    M6, b6, m13 = s41.state_mats(m, d)
    opt = s41.NMPC4(use_ee=True)
    r = opt.solve(x0, P_REF, np.array([1, 0, 0, 0]), ETA_REF,
                  0.0, 0.0, 0.0, c.hover_forces(m, d)[0], M6, b6, m13, None)
    u0 = np.asarray(r['U'][:, 0]).copy()
    # Instantaneous acceleration under u0 at the start of the interval.
    xdot = np.array(s41.FD4_FUN(x0, u0, u0[0:4], M6, b6, m13,
                                0.0, 0.0, 0.0)).ravel()
    return x0, r, u0, xdot


def state_row(d):
    s = n.qpos_to_state(d)
    return {
        'p_x': s[0], 'p_y': s[1], 'p_z': s[2],
        'v_x': s[3], 'v_y': s[4], 'v_z': s[5],
        'q_w': s[6], 'q_x': s[7], 'q_y': s[8], 'q_z': s[9],
        'omega_x': s[10], 'omega_y': s[11], 'omega_z': s[12],
        'eta': s[13], 'eta_dot': s[14],
    }


def write_csv(name, rows):
    if not rows:
        return
    keys = []
    for r in rows:
        for k in r.keys():
            if k not in keys:
                keys.append(k)
    with open(os.path.join(OUT, name), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        for r in rows:
            w.writerow(r)


def run_open_loop(m, d, aids, u0, eta_des):
    v0 = np.array(d.qvel[:6]).copy()
    rows = []
    for i, a in enumerate(aids):
        d.ctrl[a] = float(u0[i])
    for k in range(51):
        fa = np.array([d.actuator_force[a] for a in aids])
        tau = inverse_arm_tau(m, d, eta_des, fa)
        s = state_row(d)
        row = {'mode': 'open_loop_u0', 't_s': k * TSTEP,
               'tau_arm': tau, 'f_sum_actual': float(np.sum(fa)),
               'f_cmd_sum': float(np.sum(u0[0:4]))}
        for i in range(4):
            row[f'f_cmd_{i+1}'] = float(u0[i])
            row[f'f_actual_{i+1}'] = float(fa[i])
        row.update(s)
        row['a_inst_x'], row['a_inst_y'], row['a_inst_z'] = map(float, d.qacc[0:3])
        row['alpha_inst_x'], row['alpha_inst_y'], row['alpha_inst_z'] = map(float, d.qacc[3:6])
        rows.append(row)
        if k == 50:
            break
        d.ctrl[m.actuator('arm_motor').id] = tau
        mujoco.mj_step(m, d)
    return rows


def run_indi_mode(m, d, aids, u0, eta_des, target, mode):
    v0 = np.array(d.qvel[:6]).copy()
    q0 = np.array(d.qpos[3:7]).copy()
    indi = INDI(); indi.reset(d)
    last = {'ok': True, 'a_mpc': np.asarray(target['a']).copy(),
            'alpha_mpc': np.asarray(target['alpha']).copy(),
            'eta_ddot_mpc': float(target['eta_dd']),
            'u0': np.asarray(u0).copy()}
    rows = []
    first_cmd = None
    first_diff = None
    cum_thrust = 0.0
    for k in range(50):
        do_ctrl = (k % 2 == 0)
        if do_ctrl:
            f_cmd, ilog = indi.step(m, d, last, ETA_REF, k * TSTEP)
            for i, a in enumerate(aids):
                d.ctrl[a] = float(f_cmd[i])
            diff = np.asarray(f_cmd) - np.asarray(u0[0:4])
            if first_cmd is None:
                first_cmd = np.asarray(f_cmd).copy()
                first_diff = diff.copy()
            cum_thrust += float(np.sum(f_cmd) - np.sum(u0[0:4])) * 2 * TSTEP
        fa = np.array([d.actuator_force[a] for a in aids])
        tau = inverse_arm_tau(m, d, eta_des, fa)
        if do_ctrl:
            s = state_row(d)
            row = {'mode': mode, 't_s': k * TSTEP, 'control_index': k // 2,
                   'tau_arm': tau, 'u0_sum': float(np.sum(u0[0:4])),
                   'f_cmd_sum': float(np.sum(f_cmd)), 'f_actual_sum': float(np.sum(fa)),
                   'cum_thrust_diff_Ns': cum_thrust}
            for i in range(4):
                row[f'u0_{i+1}'] = float(u0[i])
                row[f'f_cmd_{i+1}'] = float(f_cmd[i])
                row[f'f_actual_{i+1}'] = float(fa[i])
            row.update(s)
            tc = np.asarray(ilog['t_cmd'])
            for i, nm in enumerate(['x', 'y', 'z']):
                row[f't_cmd_{nm}'] = float(tc[i])
                row[f'a_filtered_{nm}'] = float(ilog['a_filtered'][i])
                row[f'alpha_filtered_{nm}'] = float(ilog['alpha_filtered'][i])
            for i in range(len(ilog['allocation_residual'])):
                row[f'alloc_res_{i+1}'] = float(ilog['allocation_residual'][i])
            row['a_inst_x'], row['a_inst_y'], row['a_inst_z'] = map(float, d.qacc[0:3])
            row['alpha_inst_x'], row['alpha_inst_y'], row['alpha_inst_z'] = map(float, d.qacc[3:6])
            rows.append(row)
        d.ctrl[m.actuator('arm_motor').id] = tau
        mujoco.mj_step(m, d)
    fa = np.array([d.actuator_force[a] for a in aids])
    s = state_row(d)
    row = {'mode': mode, 't_s': 0.05, 'control_index': 25, 'tau_arm': tau,
           'u0_sum': float(np.sum(u0[0:4])), 'f_cmd_sum': float(np.sum(f_cmd)),
           'f_actual_sum': float(np.sum(fa)), 'cum_thrust_diff_Ns': cum_thrust}
    for i in range(4):
        row[f'u0_{i+1}'] = float(u0[i]); row[f'f_cmd_{i+1}'] = float(f_cmd[i]); row[f'f_actual_{i+1}'] = float(fa[i])
    row.update(s)
    rows.append(row)
    summary = {
        'mode': mode,
        'first_f_cmd': first_cmd.tolist(),
        'first_f_cmd_sum': float(np.sum(first_cmd)),
        'first_diff_vs_u0': first_diff.tolist(),
        'first_diff_norm': float(np.linalg.norm(first_diff)),
        'f_actual_avg_sum': float(np.mean([r['f_actual_sum'] for r in rows[:-1]])),
        'f_cmd_avg_sum': float(np.mean([r['f_cmd_sum'] for r in rows[:-1]])),
        'x50': state_row(d),
        'a_avg': ((np.array([state_row(d)[k] for k in ['v_x','v_y','v_z']]) - v0[3:6]) / 0.05).tolist(),
        'alpha_avg': ((np.array([state_row(d)[k] for k in ['omega_x','omega_y','omega_z']]) - v0[3:6]) / 0.05).tolist(),
        'q50': np.array(d.qpos[3:7]).copy().tolist(),
        'q0': q0.tolist(),
        'cum_thrust_diff_Ns': cum_thrust,
    }
    return rows, summary


def run_indi_ff(m, d, aids, u0, eta_des, X, f_meas, M6, b6, m13, tau_rotor, mode):
    """u0 feedforward + INDI residual against the nominal first-interval trajectory."""
    v0 = np.array(d.qvel[:6]).copy()
    q0 = np.array(d.qpos[3:7]).copy()
    indi = INDI(); indi.reset(d)
    H = n.H_BODY4
    f_ff = np.asarray(u0[0:4], dtype=float).copy()
    wrench_ff = H @ f_ff
    t_ff = np.array([float(np.sum(f_ff)), 0.0, 0.0])
    tau_ff = np.asarray(wrench_ff[1:4], dtype=float).copy()
    rows = []
    first_cmd = None
    first_diff = None
    cum_thrust = 0.0
    for k in range(50):
        do_ctrl = (k % 2 == 0)
        if do_ctrl:
            # Nominal state and rotor force at the current time in the first interval.
            frac = min(1.0, (k * TSTEP) / 0.05)
            x_nom = X[:, 0] + (X[:, 1] - X[:, 0]) * frac
            f_nom = f_meas + (f_ff - f_meas) * (1.0 - math.exp(-(k * TSTEP) / tau_rotor))
            xdot_nom = np.array(s41.FD4_FUN(
                x_nom, np.asarray(u0), f_nom, M6, b6, m13,
                0.0, 0.0, 0.0)).ravel()
            a_nom = xdot_nom[3:6]
            alpha_nom = xdot_nom[10:13]
            eta_dd_nom = float(xdot_nom[14])

            M = np.zeros((m.nv, m.nv)); mujoco.mj_fullM(m, M, d.qM)
            f_act = np.array([d.actuator_force[a] for a in aids])
            a_f = np.array(d.qacc[0:3]).copy()
            alpha_f = np.array(d.qacc[3:6]).copy()
            eta_dd_f = float(d.qacc[6])
            M11 = M[0:3, 0:3]; M12 = M[0:3, 3:6]; M13 = M[0:3, 6:7]
            M22 = M[3:6, 3:6]; M23 = M[3:6, 6:7]
            # Correction is zero when actual acceleration equals the nominal
            # acceleration of the u0 feedforward trajectory.
            t_cmd = (t_ff + M11 @ (a_nom - a_f) + M12 @ (alpha_nom - alpha_f)
                     + M13[:, 0] * (eta_dd_nom - eta_dd_f))
            tau_cmd = (tau_ff + M12.T @ (a_nom - a_f) + M22 @ (alpha_nom - alpha_f)
                       + M23[:, 0] * (eta_dd_nom - eta_dd_f))
            F_des = float(np.linalg.norm(t_cmd))
            f_raw = np.linalg.solve(H, np.array([F_des, *tau_cmd]))
            f_cmd = np.clip(f_raw, 0.0, 4.0)
            for i, a in enumerate(aids):
                d.ctrl[a] = float(f_cmd[i])
            diff = np.asarray(f_cmd) - f_ff
            if first_cmd is None:
                first_cmd = np.asarray(f_cmd).copy()
                first_diff = diff.copy()
            cum_thrust += float(np.sum(f_cmd) - np.sum(f_ff)) * 2 * TSTEP
        fa = np.array([d.actuator_force[a] for a in aids])
        tau = inverse_arm_tau(m, d, eta_des, fa)
        if do_ctrl:
            s = state_row(d)
            row = {'mode': mode, 't_s': k * TSTEP, 'control_index': k // 2,
                   'tau_arm': tau, 'u0_sum': float(np.sum(f_ff)),
                   'f_cmd_sum': float(np.sum(f_cmd)), 'f_actual_sum': float(np.sum(fa)),
                   'cum_thrust_diff_Ns': cum_thrust}
            for i in range(4):
                row[f'u0_{i+1}'] = float(f_ff[i])
                row[f'f_cmd_{i+1}'] = float(f_cmd[i])
                row[f'f_actual_{i+1}'] = float(fa[i])
            row.update(s)
            for i, nm in enumerate(['x', 'y', 'z']):
                row[f'a_nom_{nm}'] = float(a_nom[i])
                row[f'a_filtered_{nm}'] = float(a_f[i])
                row[f't_cmd_{nm}'] = float(t_cmd[i])
            for i in range(4):
                row[f'alloc_res_{i+1}'] = float((H @ f_cmd)[i] - np.array([F_des, *tau_cmd])[i])
            row['a_inst_x'], row['a_inst_y'], row['a_inst_z'] = map(float, d.qacc[0:3])
            row['alpha_inst_x'], row['alpha_inst_y'], row['alpha_inst_z'] = map(float, d.qacc[3:6])
            rows.append(row)
        d.ctrl[m.actuator('arm_motor').id] = tau
        mujoco.mj_step(m, d)
    fa = np.array([d.actuator_force[a] for a in aids])
    s = state_row(d)
    row = {'mode': mode, 't_s': 0.05, 'control_index': 25, 'tau_arm': tau,
           'u0_sum': float(np.sum(f_ff)), 'f_cmd_sum': float(np.sum(f_cmd)),
           'f_actual_sum': float(np.sum(fa)), 'cum_thrust_diff_Ns': cum_thrust}
    for i in range(4):
        row[f'u0_{i+1}'] = float(f_ff[i]); row[f'f_cmd_{i+1}'] = float(f_cmd[i]); row[f'f_actual_{i+1}'] = float(fa[i])
    row.update(s)
    rows.append(row)
    summary = {
        'mode': mode,
        'first_f_cmd': first_cmd.tolist(),
        'first_f_cmd_sum': float(np.sum(first_cmd)),
        'first_diff_vs_u0': first_diff.tolist(),
        'first_diff_norm': float(np.linalg.norm(first_diff)),
        'f_actual_avg_sum': float(np.mean([r['f_actual_sum'] for r in rows[:-1]])),
        'f_cmd_avg_sum': float(np.mean([r['f_cmd_sum'] for r in rows[:-1]])),
        'x50': state_row(d),
        'a_avg': ((np.array([state_row(d)[k] for k in ['v_x','v_y','v_z']]) - v0[3:6]) / 0.05).tolist(),
        'alpha_avg': ((np.array([state_row(d)[k] for k in ['omega_x','omega_y','omega_z']]) - v0[3:6]) / 0.05).tolist(),
        'q50': np.array(d.qpos[3:7]).copy().tolist(),
        'q0': q0.tolist(),
        'cum_thrust_diff_Ns': cum_thrust,
    }
    return rows, summary


def main():
    # Reference solve
    m, d, aids, fh, adr = model_setup()
    x0, r, u0, xdot = solve_nmpc(m, d)
    a_inst = xdot[3:6].copy()
    alpha_inst = xdot[10:13].copy()
    eta_inst = float(xdot[14])
    print('u0', u0, 'sum', float(np.sum(u0[:4])))
    print('a_mpc_avg', r['a_mpc'], 'a_inst_u0', a_inst)
    print('alpha_avg', r['alpha_mpc'], 'alpha_inst_u0', alpha_inst)
    print('eta_dd_avg', r['eta_ddot_mpc'], 'eta_dd_inst_u0', eta_inst)

    # Open loop
    m2, d2, aids2, _, _ = model_setup()
    _, r2, u02, xdot2 = solve_nmpc(m2, d2)
    assert np.allclose(u02, u0, atol=1e-12)
    open_v0 = np.array(d2.qvel[:3]).copy()
    rows_open = run_open_loop(m2, d2, aids2, u02, float(r2['eta_ddot_mpc']))

    # Baseline: interval-average target, original INDI semantics
    m3, d3, aids3, _, _ = model_setup()
    _, r3, u03, xdot3 = solve_nmpc(m3, d3)
    assert np.allclose(u03, u0, atol=1e-12)
    target_orig = {'a': r3['a_mpc'], 'alpha': r3['alpha_mpc'], 'eta_dd': r3['eta_ddot_mpc']}
    rows_orig, sum_orig = run_indi_mode(m3, d3, aids3, u03, float(r3['eta_ddot_mpc']),
                                        target_orig, 'original_average_target')

    # Diagnostic: instantaneous u0 target held for 50 ms (does not keep u0 feedforward)
    m4, d4, aids4, _, _ = model_setup()
    _, r4, u04, xdot4 = solve_nmpc(m4, d4)
    assert np.allclose(u04, u0, atol=1e-12)
    target_fix = {'a': xdot4[3:6], 'alpha': xdot4[10:13], 'eta_dd': float(xdot4[14])}
    rows_fix, sum_fix = run_indi_mode(m4, d4, aids4, u04, float(r4['eta_ddot_mpc']),
                                      target_fix, 'instantaneous_target_only')

    # Repair: u0 feedforward + residual INDI against nominal first-interval trajectory
    m5, d5, aids5, _, _ = model_setup()
    _, r5, u05, xdot5 = solve_nmpc(m5, d5)
    assert np.allclose(u05, u0, atol=1e-12)
    M6, b6, m13 = s41.state_mats(m5, d5)
    f_meas = np.array([d5.actuator_force[a] for a in aids5])
    rows_ff, sum_ff = run_indi_ff(m5, d5, aids5, u05, float(r5['eta_ddot_mpc']),
                                  r5['X'], f_meas, M6, b6, m13,
                                  0.05, 'u0_feedforward_plus_residual')

    write_csv('R2_STAGE43_A_FEEDFORWARD_50MS.csv', rows_open + rows_orig + rows_fix + rows_ff)

    summary = {
        'u0': u0.tolist(), 'u0_sum': float(np.sum(u0[:4])),
        'a_mpc_avg': r['a_mpc'].tolist(),
        'alpha_mpc_avg': r['alpha_mpc'].tolist(),
        'eta_dd_mpc_avg': float(r['eta_ddot_mpc']),
        'a_inst_u0': a_inst.tolist(),
        'alpha_inst_u0': alpha_inst.tolist(),
        'eta_dd_inst_u0': eta_inst,
        'source_semantics': {
            'stage41_a_mpc': '(X[:,1]-x0)/DT, 50 ms interval average',
            'stage3_indi_input': 'FD_FUN(x0,u0), instantaneous acceleration under u0',
            'repair': 'pass u0 as feedforward and add only the measured residual against the nominal first-interval trajectory',
        },
        'open_loop': {
            'x50': state_row(d2),
            'a_avg': ((np.array([state_row(d2)[k] for k in ['v_x','v_y','v_z']]) - open_v0) / 0.05).tolist(),
        },
        'original': sum_orig,
        'instantaneous_target_only': sum_fix,
        'u0_feedforward_plus_residual': sum_ff,
    }
    with open(os.path.join(OUT, 'R2_STAGE43_A_FEEDFORWARD_SUMMARY.json'), 'w') as f:
        json.dump(summary, f, indent=2)
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()
