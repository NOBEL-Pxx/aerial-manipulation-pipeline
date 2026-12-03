import csv, json, math, os, sys
import numpy as np, mujoco
import stage3_common as c, stage3_nmpc as n
import stage42_audit as a
from stage3_closed_loop import INDI

ROOT = '/mnt/c/Users/Administrator/Documents/ChatGPT/青苗计划/FixedRotorArm/R2'
ETA = math.radians(-90.0)
P_Y = float(sys.argv[1]) if len(sys.argv) > 1 else 0.10
P_REF = np.array([0.0, P_Y, 1.0])  # lateral reference, no wall
PATH = c.ROOT / 'model' / 'underactuated_arm_stage4_nowall.xml'


def main():
    m, d, aids, fh, adr = a.model_setup(PATH)
    x0, r = a.solve_nmpc(m, d, p_ref=P_REF, eta_ref=ETA, use_ee=True)
    u0 = np.asarray(r['U'][:, 0]).copy()
    tau_u0_x = float(n.H_BODY4[1, :] @ u0[0:4])
    print('NMPC lateral', r['ok'], 'u0', u0, 'alpha_des', r['alpha_mpc'],
          'a_des', r['a_mpc'], 'tau_u0_x', tau_u0_x)

    # hold arm at -90 with eta_dd=0; INDI uses the same eta hold
    indi = INDI(); indi.reset(d)
    last = {'ok': r['ok'], 'a_mpc': r['a_mpc'].copy(),
            'alpha_mpc': r['alpha_mpc'].copy(), 'eta_ddot_mpc': 0.0,
            'u0': u0.copy()}
    rows = []
    first = None
    cum = 0.0
    for k in range(50):
        do = (k % 2 == 0)
        if do:
            f_cmd, ilog = indi.step(m, d, last, ETA, k * 0.001)
            for i, aa in enumerate(aids):
                d.ctrl[aa] = float(f_cmd[i])
            diff = np.asarray(f_cmd) - u0[0:4]
            if first is None and np.max(np.abs(diff)) > 1e-12:
                first = {'t_s': k * 0.001, 'diff': diff.tolist(),
                         'f_cmd': np.asarray(f_cmd).tolist()}
            cum += float(np.sum(f_cmd) - np.sum(u0[0:4])) * 0.002
        fa = np.array([d.actuator_force[aa] for aa in aids])
        tau, _, _, _ = a.inverse_arm_tau(m, d, 0.0, fa)
        if do:
            s = a.state_row(d)
            row = {'t_s': k * 0.001, 'control_index': k // 2,
                   'tau_arm': tau, 'u0_sum': float(np.sum(u0[0:4])),
                   'f_cmd_sum': float(np.sum(f_cmd)), 'f_actual_sum': float(np.sum(fa)),
                   'cum_thrust_diff_Ns': cum,
                   'tau_u0_x': tau_u0_x,
                   'alpha_des_x': float(r['alpha_mpc'][0]),
                   'a_des_y': float(r['a_mpc'][1]),
                   'tau_cmd_x': float(ilog['tx_des']),
                   'tau_f_x': float(ilog['tau_f'][0]),
                   'tau_cmd_y': float(ilog['ty_des']),
                   'tau_cmd_z': float(ilog['tz_des']),
                   'omega_x': float(s['omega_x']), 'omega_y': float(s['omega_y']),
                   'omega_z': float(s['omega_z']),
                   'a_world_x': float(d.qacc[0]), 'a_world_y': float(d.qacc[1]),
                   'a_world_z': float(d.qacc[2]),
                   'alpha_world_x': float(d.qacc[3]),
                   'p_x': float(s['p_x']), 'p_y': float(s['p_y']), 'p_z': float(s['p_z']),
                   'v_x': float(s['v_x']), 'v_y': float(s['v_y']), 'v_z': float(s['v_z']),
                   'q_w': float(s['q_w']), 'q_x': float(s['q_x']),
                   'q_y': float(s['q_y']), 'q_z': float(s['q_z']),
                   'eta': float(s['eta']), 'eta_dot': float(s['eta_dot']),
                   'a_filtered_x': float(ilog['a_filtered'][0]),
                   'a_filtered_y': float(ilog['a_filtered'][1]),
                   'alpha_filtered_x': float(ilog['alpha_filtered'][0]),
                   }
            for i, aa in enumerate(aids):
                row[f'f_cmd_{i+1}'] = float(f_cmd[i])
                row[f'f_actual_{i+1}'] = float(fa[i])
            rows.append(row)
        d.ctrl[m.actuator('arm_motor').id] = tau
        mujoco.mj_step(m, d)
    # final sample
    fa = np.array([d.actuator_force[aa] for aa in aids])
    s = a.state_row(d)
    row = {'t_s': 0.05, 'control_index': 25, 'tau_arm': tau,
           'u0_sum': float(np.sum(u0[0:4])), 'f_cmd_sum': float(np.sum(f_cmd)),
           'f_actual_sum': float(np.sum(fa)), 'cum_thrust_diff_Ns': cum,
           'tau_u0_x': tau_u0_x, 'alpha_des_x': float(r['alpha_mpc'][0]),
           'a_des_y': float(r['a_mpc'][1]),
           'tau_cmd_x': float(ilog['tx_des']), 'tau_f_x': float(ilog['tau_f'][0]),
           'tau_cmd_y': float(ilog['ty_des']), 'tau_cmd_z': float(ilog['tz_des']),
           'omega_x': float(s['omega_x']), 'omega_y': float(s['omega_y']),
           'omega_z': float(s['omega_z']),
           'a_world_x': float(d.qacc[0]), 'a_world_y': float(d.qacc[1]),
           'a_world_z': float(d.qacc[2]), 'alpha_world_x': float(d.qacc[3]),
           'p_x': float(s['p_x']), 'p_y': float(s['p_y']), 'p_z': float(s['p_z']),
           'v_x': float(s['v_x']), 'v_y': float(s['v_y']), 'v_z': float(s['v_z']),
           'q_w': float(s['q_w']), 'q_x': float(s['q_x']), 'q_y': float(s['q_y']),
           'q_z': float(s['q_z']), 'eta': float(s['eta']), 'eta_dot': float(s['eta_dot']),
           'a_filtered_x': float(ilog['a_filtered'][0]),
           'a_filtered_y': float(ilog['a_filtered'][1]),
           'alpha_filtered_x': float(ilog['alpha_filtered'][0])}
    for i, aa in enumerate(aids):
        row[f'f_cmd_{i+1}'] = float(f_cmd[i]); row[f'f_actual_{i+1}'] = float(fa[i])
    rows.append(row)
    a.write_csv('R2_STAGE42_LATERAL_50MS_{:+.2f}.csv'.format(P_Y), rows)

    mean = lambda key: float(np.mean([x[key] for x in rows[:-1]]))
    summary = {
        'model': str(PATH.name), 'p_ref': P_REF.tolist(), 'eta_ref_deg': -90.0,
        'nmpc_ok': bool(r['ok']), 'u0': u0.tolist(),
        'alpha_des_x': float(r['alpha_mpc'][0]), 'a_des_y': float(r['a_mpc'][1]),
        'tau_u0_x': tau_u0_x,
        'tau_cmd_x_mean': mean('tau_cmd_x'), 'tau_cmd_x_first': rows[0]['tau_cmd_x'],
        'tau_f_x_mean': mean('tau_f_x'),
        'omega_x_mean': mean('omega_x'), 'omega_x_end': rows[-1]['omega_x'],
        'alpha_world_x_mean': mean('alpha_world_x'),
        'a_world_y_mean': mean('a_world_y'), 'a_world_y_end': rows[-1]['a_world_y'],
        'v_y_mean': mean('v_y'), 'v_y_end': rows[-1]['v_y'],
        'p_y_mean': mean('p_y'), 'p_y_end': rows[-1]['p_y'],
        'q_x_end': rows[-1]['q_x'], 'eta_end': rows[-1]['eta'],
        'first_rewrite': first, 'cum_thrust_diff_Ns': cum,
        'sign_relation': {
            'alpha_des_x_sign': int(np.sign(r['alpha_mpc'][0])),
            'tau_cmd_x_sign': int(np.sign(mean('tau_cmd_x'))),
            'omega_x_sign': int(np.sign(mean('omega_x'))),
            'a_y_sign': int(np.sign(mean('a_world_y'))),
            'v_y_sign': int(np.sign(mean('v_y'))),
            'p_y_sign': int(np.sign(rows[-1]['p_y'])),
        },
    }
    with open(os.path.join(ROOT, 'R2_STAGE42_LATERAL_SUMMARY_{:+.2f}.json'.format(P_Y)), 'w') as f:
        json.dump(summary, f, indent=2)
    print(json.dumps(summary, indent=2))


main()
