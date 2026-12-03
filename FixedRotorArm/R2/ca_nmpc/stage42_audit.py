import csv, json, math, os, time
import numpy as np, mujoco
import stage3_common as c, stage3_nmpc as n
import stage41_nmpc as s41
from stage3_closed_loop import INDI

ROOT = '/mnt/c/Users/Administrator/Documents/ChatGPT/青苗计划/FixedRotorArm/R2'
OUT = ROOT
DT_TEST = 0.05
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
    return float(np.clip(tau, -n.ARM_TAU_MAX, n.ARM_TAU_MAX)), M, b, a_b


def arm_pd_eta_dd(eta_cmd, d):
    """PD joint acceleration; must be passed to inverse_arm_tau, never eta."""
    return float(n.ARM_KP * (eta_cmd - d.qpos[7]) - n.ARM_KD * d.qvel[6])


def solve_nmpc(m, d, p_ref=P_REF, eta_ref=ETA_REF, use_ee=True):
    x0 = n.qpos_to_state(d)
    fh, _, _ = c.hover_forces(m, d)
    M6, b6, m13 = s41.state_mats(m, d)
    opt = s41.NMPC4(use_ee=use_ee)
    r = opt.solve(x0, p_ref, np.array([1, 0, 0, 0]), eta_ref, 0.0, 0.0, 0.0,
                  fh, M6, b6, m13, None)
    return x0, r


def state_row(d):
    s = n.qpos_to_state(d)
    return {
        'p_x': s[0], 'p_y': s[1], 'p_z': s[2],
        'v_x': s[3], 'v_y': s[4], 'v_z': s[5],
        'q_w': s[6], 'q_x': s[7], 'q_y': s[8], 'q_z': s[9],
        'omega_x': s[10], 'omega_y': s[11], 'omega_z': s[12],
        'eta': s[13], 'eta_dot': s[14],
    }


def quat_angle(q1, q2):
    d = abs(float(np.dot(np.asarray(q1), np.asarray(q2))))
    return 2.0 * math.acos(min(1.0, d))


def quat_err_vec(q, qref):
    return c.quat_error_vec(np.asarray(q), np.asarray(qref))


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


def run_open_loop(m, d, aids, r, u0, eta_des):
    v0 = np.array(d.qvel[:6]).copy()
    q0 = np.array(d.qpos[3:7]).copy()
    rows = []
    # f_cmd constant u0; set at t=0, never changed by INDI
    for i, a in enumerate(aids):
        d.ctrl[a] = float(u0[i])
    for k in range(51):
        fa = np.array([d.actuator_force[a] for a in aids])
        tau, _, _, _ = inverse_arm_tau(m, d, eta_des, fa)
        s = state_row(d)
        row = {'t_s': k * TSTEP, 'phase': 'open_loop_u0',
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
    return rows, v0, q0


def run_indi(m, d, aids, r, u0, eta_des, eta_hold=False):
    v0 = np.array(d.qvel[:6]).copy()
    q0 = np.array(d.qpos[3:7]).copy()
    indi = INDI(); indi.reset(d)
    last = {'ok': r['ok'], 'a_mpc': r['a_mpc'].copy(),
            'alpha_mpc': r['alpha_mpc'].copy(),
            'eta_ddot_mpc': 0.0 if eta_hold else float(r['eta_ddot_mpc']),
            'u0': np.asarray(u0).copy()}
    rows = []
    first_rewrite = None
    cum_thrust = 0.0
    for k in range(50):
        do_ctrl = (k % 2 == 0)
        ilog = None
        if do_ctrl:
            f_cmd, ilog = indi.step(m, d, last, ETA_REF, k * TSTEP)
            for i, a in enumerate(aids):
                d.ctrl[a] = float(f_cmd[i])
            diff = np.asarray(f_cmd) - np.asarray(u0[0:4])
            if first_rewrite is None and np.max(np.abs(diff)) > 1e-12:
                first_rewrite = {'t_s': k * TSTEP, 'diff': diff.copy(),
                                 'f_cmd': np.asarray(f_cmd).copy()}
            cum_thrust += float(np.sum(f_cmd) - np.sum(u0[0:4])) * 2 * TSTEP
        fa = np.array([d.actuator_force[a] for a in aids])
        tau, _, _, _ = inverse_arm_tau(m, d, eta_des, fa)
        if do_ctrl:
            s = state_row(d)
            row = {'t_s': k * TSTEP, 'control_index': k // 2,
                   'tau_arm': tau, 'u0_sum': float(np.sum(u0[0:4])),
                   'f_cmd_sum': float(np.sum(f_cmd)), 'f_actual_sum': float(np.sum(fa)),
                   'first_rewrite': int(first_rewrite is not None),
                   'cum_thrust_diff_Ns': cum_thrust}
            for i in range(4):
                row[f'u0_{i+1}'] = float(u0[i])
                row[f'f_cmd_{i+1}'] = float(f_cmd[i])
                row[f'f_actual_{i+1}'] = float(fa[i])
            row.update(s)
            tc = np.asarray(ilog['t_cmd']); tauc = np.array([ilog['tx_des'], ilog['ty_des'], ilog['tz_des']])
            for i, nm in enumerate(['x', 'y', 'z']):
                row[f't_cmd_{nm}'] = float(tc[i])
                row[f'tau_cmd_{nm}'] = float(tauc[i])
                row[f'a_filtered_{nm}'] = float(ilog['a_filtered'][i])
                row[f'alpha_filtered_{nm}'] = float(ilog['alpha_filtered'][i])
            for i in range(len(ilog['allocation_residual'])):
                row[f'alloc_res_{i+1}'] = float(ilog['allocation_residual'][i])
            row['a_inst_x'], row['a_inst_y'], row['a_inst_z'] = map(float, d.qacc[0:3])
            row['alpha_inst_x'], row['alpha_inst_y'], row['alpha_inst_z'] = map(float, d.qacc[3:6])
            rows.append(row)
        d.ctrl[m.actuator('arm_motor').id] = tau
        mujoco.mj_step(m, d)
    # final sample at 50 ms from MuJoCo state, no extra command
    fa = np.array([d.actuator_force[a] for a in aids])
    s = state_row(d)
    row = {'t_s': 0.05, 'control_index': 25, 'tau_arm': tau,
           'u0_sum': float(np.sum(u0[0:4])), 'f_cmd_sum': float(np.sum(f_cmd)),
           'f_actual_sum': float(np.sum(fa)), 'first_rewrite': int(first_rewrite is not None),
           'cum_thrust_diff_Ns': cum_thrust}
    for i in range(4):
        row[f'u0_{i+1}'] = float(u0[i]); row[f'f_cmd_{i+1}'] = float(f_cmd[i]); row[f'f_actual_{i+1}'] = float(fa[i])
    row.update(s)
    rows.append(row)
    return rows, v0, q0, first_rewrite, last


def main():
    m, d, aids, fh, adr = model_setup()
    x0, r = solve_nmpc(m, d)
    u0 = np.asarray(r['U'][:, 0]).copy()
    print('NMPC', r['ok'], r['status'], 'u0', u0, 'sum', u0[:4].sum())
    print('X1 p', r['X'][0:3, 1], 'v', r['X'][3:6, 1], 'q', r['X'][6:10, 1])
    print('a_des', r['a_mpc'], 'alpha', r['alpha_mpc'], 'eta_dd', r['eta_ddot_mpc'])
    print('actuator meta', {'timestep': m.opt.timestep,
                            'filterexact': int(getattr(m.opt, 'filterexact', -1)),
                            'actearly': int(getattr(m.opt, 'actearly', -1)),
                            'dynprm': [float(m.actuator_dynprm[i][0]) for i in range(m.nu)],
                            'actuator_actadr': adr,
                            'initial_act': [float(d.act[a]) for a in adr]})

    # P2-A open loop; reset to exact initial state
    m2, d2, aids2, fh2, _ = model_setup()
    x0b, rb = solve_nmpc(m2, d2)
    assert np.allclose(np.asarray(rb['U'][:, 0]), u0, atol=1e-12)
    ra, va, qa = run_open_loop(m2, d2, aids2, rb, u0, float(rb['eta_ddot_mpc']))
    # P2-B full INDI; same initial and same u0
    m3, d3, aids3, fh3, _ = model_setup()
    x0c, rc = solve_nmpc(m3, d3)
    assert np.allclose(np.asarray(rc['U'][:, 0]), u0, atol=1e-12)
    rindi, vb, qb, first_rewrite, last = run_indi(m3, d3, aids3, rc, u0, float(rc['eta_ddot_mpc']))
    x50_ol = np.array([ra[-1][k] for k in ['p_x','p_y','p_z','v_x','v_y','v_z','q_w','q_x','q_y','q_z','omega_x','omega_y','omega_z','eta','eta_dot']])
    a_ol = (x50_ol[3:6] - x0b[3:6]) / DT_TEST
    al_ol = (x50_ol[10:13] - x0b[10:13]) / DT_TEST
    eta_ol = float((x50_ol[14] - x0b[14]) / DT_TEST)

    # P0/P1 from NMPC X1 and MuJoCo final state
    X1 = np.array(rc['X'][:, 1]); x50 = np.array(n.qpos_to_state(d3))
    p0 = x0c[0:3].copy(); v0 = x0c[3:6].copy(); q0 = x0c[6:10].copy()
    omega0 = x0c[10:13].copy()
    pred = {'source': 'X1_pred_NMPC_control_interval',
            'p': X1[0:3], 'v': X1[3:6], 'q': X1[6:10], 'omega': X1[10:13],
            'eta': np.array([X1[13]]), 'eta_dot': np.array([X1[14]])}
    act = {'source': 'x50_actual_MuJoCo_state',
           'p': x50[0:3], 'v': x50[3:6], 'q': x50[6:10], 'omega': x50[10:13],
           'eta': np.array([x50[13]]), 'eta_dot': np.array([x50[14]])}
    a_pred = (X1[3:6] - v0) / DT_TEST
    a_actual = (x50[3:6] - v0) / DT_TEST
    al_pred = (X1[10:13] - omega0) / DT_TEST
    al_actual = (x50[10:13] - omega0) / DT_TEST
    eta_pred = float((X1[14] - x0c[14]) / DT_TEST)
    eta_actual = float((x50[14] - x0c[14]) / DT_TEST)

    prov_rows = []
    for tag, src in (('pred', pred), ('actual', act)):
        row = {'source': src['source']}
        for i, nm in enumerate(['x', 'y', 'z']):
            row[f'p_{nm}'] = float(src['p'][i]); row[f'v_{nm}'] = float(src['v'][i])
            row[f'omega_{nm}'] = float(src['omega'][i])
        for i, nm in enumerate(['w', 'x', 'y', 'z']):
            row[f'q_{nm}'] = float(src['q'][i])
        row['eta'] = float(src['eta'][0]); row['eta_dot'] = float(src['eta_dot'][0])
        for i, nm in enumerate(['x', 'y', 'z']):
            row[f'a_avg_{nm}'] = float(a_pred[i]) if tag == 'pred' else float(a_actual[i])
            row[f'alpha_avg_{nm}'] = float(al_pred[i]) if tag == 'pred' else float(al_actual[i])
        row['eta_dd_avg'] = eta_pred if tag == 'pred' else eta_actual
        prov_rows.append(row)
    err = {'source': 'error_actual_minus_pred'}
    for i, nm in enumerate(['x', 'y', 'z']):
        err[f'p_{nm}'] = float(act['p'][i] - pred['p'][i])
        err[f'v_{nm}'] = float(act['v'][i] - pred['v'][i])
        err[f'omega_{nm}'] = float(act['omega'][i] - pred['omega'][i])
        err[f'a_avg_{nm}'] = float(a_actual[i] - a_pred[i])
        err[f'alpha_avg_{nm}'] = float(al_actual[i] - al_pred[i])
    for i, nm in enumerate(['w', 'x', 'y', 'z']):
        err[f'q_{nm}'] = float(act['q'][i] - pred['q'][i])
    err['eta'] = float(act['eta'][0] - pred['eta'][0])
    err['eta_dot'] = float(act['eta_dot'][0] - pred['eta_dot'][0])
    err['eta_dd_avg'] = float(eta_actual - eta_pred)
    err['quat_angle_error_rad'] = quat_angle(pred['q'], act['q'])
    err['quat_vec_error_norm'] = float(np.linalg.norm(quat_err_vec(act['q'], pred['q'])))
    prov_rows.append(err)
    # add x0 baseline row
    base = {'source': 'x0_initial_MuJoCo_state'}
    for i, nm in enumerate(['x', 'y', 'z']):
        base[f'p_{nm}'] = float(p0[i]); base[f'v_{nm}'] = float(v0[i]); base[f'omega_{nm}'] = float(omega0[i])
    for i, nm in enumerate(['w', 'x', 'y', 'z']):
        base[f'q_{nm}'] = float(q0[i])
    base['eta'] = float(x0c[13]); base['eta_dot'] = float(x0c[14])
    prov_rows.insert(0, base)
    write_csv('R2_STAGE42_STATE_PROVENANCE.csv', prov_rows)

    # P2 CSVs
    write_csv('R2_STAGE42_OPEN_LOOP_50MS.csv', ra)
    write_csv('R2_STAGE42_INDI_50MS.csv', rindi)

    # summary
    fA = np.array([[x[f'f_actual_{i+1}'] for i in range(4)] for x in ra])
    fB = np.array([[x[f'f_actual_{i+1}'] for i in range(4)] for x in rindi])
    fC = np.array([[x[f'f_cmd_{i+1}'] for i in range(4)] for x in rindi])
    sumA = fA.sum(axis=1); sumB = fB.sum(axis=1); sumC = fC.sum(axis=1)
    summary = {
        'nmpc_ok': bool(rc['ok']), 'nmpc_status': rc['status'],
        'u0': u0.tolist(), 'u0_sum': float(u0[:4].sum()),
        'x1_pred': X1.tolist(), 'x50_actual': x50.tolist(),
        'a_pred_avg': a_pred.tolist(), 'a_actual_avg': a_actual.tolist(),
        'alpha_pred_avg': al_pred.tolist(), 'alpha_actual_avg': al_actual.tolist(),
        'eta_dd_pred_avg': eta_pred, 'eta_dd_actual_avg': eta_actual,
        'open_loop_f_avg_sum': float(np.mean(sumA)), 'open_loop_f_end_sum': float(sumA[-1]),
        'open_loop_x50': x50_ol.tolist(),
        'open_loop_a_avg': a_ol.tolist(), 'open_loop_alpha_avg': al_ol.tolist(),
        'open_loop_eta_dd_avg': eta_ol,
        'open_loop_err_vs_pred': {
            'p': (x50_ol[0:3] - X1[0:3]).tolist(),
            'v': (x50_ol[3:6] - X1[3:6]).tolist(),
            'q': (x50_ol[6:10] - X1[6:10]).tolist(),
            'omega': (x50_ol[10:13] - X1[10:13]).tolist(),
            'eta': float(x50_ol[13] - X1[13]),
            'eta_dot': float(x50_ol[14] - X1[14]),
            'a': (a_ol - a_pred).tolist(),
            'alpha': (al_ol - al_pred).tolist(),
            'eta_dd': float(eta_ol - eta_pred),
        },
        'indi_f_avg_sum': float(np.mean(sumB)), 'indi_f_end_sum': float(sumB[-1]),
        'indi_cmd_avg_sum': float(np.mean(sumC)), 'indi_cmd_end_sum': float(sumC[-1]),
        'first_rewrite': None if first_rewrite is None else {
            't_s': first_rewrite['t_s'], 'f_cmd': first_rewrite['f_cmd'].tolist(),
            'diff': first_rewrite['diff'].tolist()},
        'cum_thrust_diff_Ns_final': float(rindi[-1]['cum_thrust_diff_Ns']),
        'filter_tau_xml': 0.05,
        'timestep': float(m.opt.timestep),
        'filterexact': int(getattr(m.opt, 'filterexact', -1)),
        'actearly': int(getattr(m.opt, 'actearly', -1)),
        'initial_act': [float(d.act[a]) for a in adr],
        'prior_stage41_json_has_X1': False,
    }
    with open(os.path.join(OUT, 'R2_STAGE42_META.json'), 'w') as f:
        json.dump(summary, f, indent=2)
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()
