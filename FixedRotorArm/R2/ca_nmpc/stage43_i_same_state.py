import csv, json, math
import numpy as np
import mujoco

import stage3_common as c
import stage3_nmpc as n
import stage42_audit as a
import stage41_nmpc as s41

PATH = c.ROOT / 'model' / 'underactuated_arm_stage4_nowall.xml'
ETA = math.radians(-90.0)
OUT = c.ROOT.parent


def main():
    m, d, aids, fh, adr = a.model_setup(PATH)
    x0 = n.qpos_to_state(d)
    M6_0, b6_0, m13_0 = s41.state_mats(m, d)
    opt = s41.NMPC4(use_ee=True)
    r = opt.solve(x0, np.array([0.0, 0.05, 1.0]), np.array([1, 0, 0, 0]), ETA, 0.0, 0.0, 0.0,
                  fh, M6_0, b6_0, m13_0, None)
    u0 = np.array(r['U'][:, 0])
    rows = []
    for k in range(51):
        mujoco.mj_subtreeVel(m, d)
        q = np.array(d.qpos[3:7])
        R = c.quat_to_rot(q)
        f = np.array([d.actuator_force[aa] for aa in aids])
        thrust_w = R @ np.array([0.0, 0.0, float(np.sum(f))])
        gen6 = np.r_[thrust_w, n.H_BODY4[1:4, :] @ f]
        M6a, b6a, m13a = s41.state_mats(m, d)
        eta_dd = float(d.qacc[6])
        acc_actual = np.linalg.solve(M6a, gen6 - b6a - m13a * eta_dd)
        acc_frozen = np.linalg.solve(M6_0, gen6 - b6_0 - m13_0 * eta_dd)
        qacc = np.array(d.qacc[:6])
        row = {
            'k': k, 't_s': k * 0.001,
            'f_sum': float(np.sum(f)), 'f0': float(f[0]), 'f1': float(f[1]),
            'f2': float(f[2]), 'f3': float(f[3]),
            'qacc_y': float(qacc[1]), 'qacc_z': float(qacc[2]),
            'qacc_alpha_x': float(qacc[3]),
            'actual_matrix_y': float(acc_actual[1]),
            'frozen_matrix_y': float(acc_frozen[1]),
            'same_state_residual_y': float(qacc[1] - acc_actual[1]),
            'q_x': float(d.qpos[4]),
            'omega_x': float(d.qvel[3]),
            'eta_dd': eta_dd,
        }
        rows.append(row)
        if k == 50: break
        for i, aa in enumerate(aids):
            d.ctrl[aa] = float(u0[i])
        eta_dd_des = a.arm_pd_eta_dd(ETA, d)
        tau, _, _, _ = a.inverse_arm_tau(m, d, eta_dd_des, np.array([d.actuator_force[aa] for aa in aids]))
        d.ctrl[m.actuator('arm_motor').id] = tau
        mujoco.mj_step(m, d)
    for row in [rows[0], rows[2], rows[10], rows[20], rows[30], rows[40], rows[50]]:
        print(json.dumps(row, indent=2))
    print('mean qacc_y', np.mean([r['qacc_y'] for r in rows[1:-1]]),
          'actual_matrix', np.mean([r['actual_matrix_y'] for r in rows[1:-1]]),
          'frozen_matrix', np.mean([r['frozen_matrix_y'] for r in rows[1:-1]]))
    with open(OUT / 'P43I_SAME_STATE_MATRIX.csv', 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
    with open(OUT / 'P43I_SAME_STATE_MATRIX.json', 'w') as fh:
        json.dump({'u0': u0.tolist(), 'rows': rows}, fh, indent=2)


if __name__ == '__main__':
    main()
