import json, math
import numpy as np
import mujoco

import stage3_common as c
import stage3_nmpc as n
import stage42_audit as a
import stage41_nmpc as s41

PATH = c.ROOT / 'model' / 'underactuated_arm_stage4_nowall.xml'
ETA = math.radians(-90.0)
OUT = c.ROOT.parent


def gen6_numeric(q, f, eta, eta_dot, eta_cmd):
    R = c.quat_to_rot(q)
    thrust_w = R @ np.array([0.0, 0.0, float(np.sum(f))])
    # no contact in this audit
    tau_c_b = np.zeros(3)
    gen = np.r_[thrust_w, n.H_BODY4[1:4, :] @ np.asarray(f) + tau_c_b]
    eta_dd = n.ARM_KP * (eta_cmd - eta) - n.ARM_KD * eta_dot
    return gen, eta_dd


def main():
    m, d, aids, fh, adr = a.model_setup(PATH)
    x0 = n.qpos_to_state(d)
    M6, b6, m13 = s41.state_mats(m, d)
    opt = s41.NMPC4(use_ee=True)
    r = opt.solve(x0, np.array([0.0, 0.05, 1.0]), np.array([1, 0, 0, 0]), ETA, 0.0, 0.0, 0.0,
                  fh, M6, b6, m13, None)
    Xs = np.array(r['X']); Us = np.array(r['U']); Fs = np.array(r['F'])
    print('ok', r['ok'], 'X shape', Xs.shape, 'U shape', Us.shape, 'F shape', Fs.shape)
    print('a_mpc', r['a_mpc'])

    rows = []
    for k in range(20):
        x = Xs[:, k]
        q = x[6:10]; eta = float(x[13]); eta_dot = float(x[14]); u = Us[:, k]
        f = Fs[:, k]
        gen, eta_dd = gen6_numeric(q, f, eta, eta_dot, u[4])
        rhs = gen - b6 - m13 * eta_dd
        a_total = np.linalg.solve(M6, rhs)
        a_thrust = np.linalg.solve(M6, gen)
        a_bias = np.linalg.solve(M6, -b6)
        a_coup = np.linalg.solve(M6, -m13 * eta_dd)
        fd = np.array(s41.FD4_FUN(x, u, f, M6, b6, m13, 0.0, 0.0, 0.0)).ravel()
        row = {
            'k': k, 't_s': k * s41.DT,
            'x_v_y': float(x[4]), 'x_v_z': float(x[5]),
            'x_q_x': float(x[7]), 'x_omega_x': float(x[10]),
            'fd_a_y': float(fd[4]), 'fd_a_z': float(fd[5]),
            'a_total_y': float(a_total[1]), 'a_total_z': float(a_total[2]),
            'a_thrust_y': float(a_thrust[1]), 'a_bias_y': float(a_bias[1]),
            'a_coupling_y': float(a_coup[1]),
            'f_sum': float(np.sum(f)), 'eta_cmd': float(u[4]),
            'alpha_x': float(a_total[3]),
        }
        if k < 20:
            row['x_next_v_y'] = float(Xs[4, k + 1])
            row['x_next_v_z'] = float(Xs[5, k + 1])
            row['dv_y_over_dt'] = float((Xs[4, k + 1] - x[4]) / s41.DT)
        rows.append(row)
        if k in (0, 1, 5, 10, 15, 19):
            print(json.dumps(row, indent=2))

    # Compare final model v_y with actual base/COM from C1.
    c1 = c.ROOT.parent / 'P43C_BASE_COM_TRACE.csv'
    import csv
    with open(c1, newline='') as fh:
        rr = list(csv.DictReader(fh))
    print('actual final base v_y', rr[-1]['base_v_y'], 'com v_y', rr[-1]['com_v_y'])

    with open(OUT / 'P43E_NMPC_BASE_TRACE.csv', 'w', newline='') as fh:
        keys = list(rows[0].keys())
        for row in rows[1:]:
            for kk in row:
                if kk not in keys: keys.append(kk)
        w = csv.DictWriter(fh, fieldnames=keys); w.writeheader(); w.writerows(rows)
    with open(OUT / 'P43E_NMPC_BASE_SUMMARY.json', 'w') as fh:
        json.dump({
            'ok': bool(r['ok']), 'a_mpc': r['a_mpc'].tolist(),
            'final_model_v_y': float(Xs[4, -1]),
            'final_model_v_z': float(Xs[5, -1]),
            'final_actual_base_v_y': float(rr[-1]['base_v_y']),
            'final_actual_com_v_y': float(rr[-1]['com_v_y']),
            'rows': rows,
        }, fh, indent=2)
    print('WROTE', OUT / 'P43E_NMPC_BASE_TRACE.csv')


if __name__ == '__main__':
    main()
