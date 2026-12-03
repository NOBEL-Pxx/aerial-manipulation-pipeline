import json, math
import numpy as np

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
    M6, b6, m13 = s41.state_mats(m, d)
    opt = s41.NMPC4(use_ee=True)
    r = opt.solve(x0, np.array([0.0, 0.05, 1.0]), np.array([1, 0, 0, 0]), ETA, 0.0, 0.0, 0.0,
                  fh, M6, b6, m13, None)
    u0 = np.array(r['U'][:, 0])
    f_eff = fh + s41.FIRST_STEP_FORCE_FRACTION * (u0[0:4] - fh)
    x = x0.copy()
    rows = []
    for k in range(51):
        xdot = np.array(s41.FD4_FUN(x, u0, f_eff, M6, b6, m13, 0.0, 0.0, 0.0)).ravel()
        row = {
            'k': k, 't_s': k * 0.001,
            'p_y': float(x[1]), 'v_y': float(x[4]),
            'q_x': float(x[7]), 'omega_x': float(x[10]),
            'a_y': float(xdot[4]), 'a_z': float(xdot[5]),
            'alpha_x': float(xdot[10]), 'eta': float(x[13]), 'eta_dot': float(x[14]),
        }
        rows.append(row)
        x = x + 0.001 * xdot
    for row in [rows[0], rows[2], rows[10], rows[20], rows[30], rows[40], rows[50]]:
        print(json.dumps(row, indent=2))
    print('model mean a_y 0..50ms', np.mean([r['a_y'] for r in rows[:-1]]),
          'final v_y', rows[-1]['v_y'], 'NMPC X1 v_y', float(np.array(r['X'])[4, 1]))
    with open(OUT / 'P43G_NMPC_MODEL_OPENLOOP.csv', 'w', newline='') as fh:
        import csv
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
    with open(OUT / 'P43G_NMPC_MODEL_OPENLOOP.json', 'w') as fh:
        json.dump({'u0': u0.tolist(), 'f_eff': f_eff.tolist(),
                   'a_mpc': r['a_mpc'].tolist(), 'rows': rows}, fh, indent=2)


if __name__ == '__main__':
    main()
