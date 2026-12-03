import csv, json, math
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
    with open(OUT / 'P43I_SAME_STATE_MATRIX.csv', newline='') as fh:
        rr = list(csv.DictReader(fh))
    fs = np.array([[float(x['f0']), float(x['f1']), float(x['f2']), float(x['f3'])] for x in rr])
    x = x0.copy()
    rows = []
    for k in range(51):
        xdot = np.array(s41.FD4_FUN(x, u0, fs[k], M6, b6, m13, 0.0, 0.0, 0.0)).ravel()
        rows.append({
            'k': k, 't_s': k * 0.001,
            'p_y': float(x[1]), 'v_y': float(x[4]),
            'q_x': float(x[7]), 'omega_x': float(x[10]),
            'a_y': float(xdot[4]), 'a_z': float(xdot[5]),
            'alpha_x': float(xdot[10]),
            'f_sum': float(np.sum(fs[k])),
            'a_y_actual': float(rr[k]['qacc_y']),
            'v_y_actual': float(rr[k]['qacc_y']),
        })
        x = x + 0.001 * xdot
    # actual v_y from C1
    with open(OUT / 'P43C_BASE_COM_TRACE.csv', newline='') as fh:
        cc = list(csv.DictReader(fh))
    for k in range(51):
        rows[k]['v_y_actual'] = float(cc[k]['base_v_y'])
    for row in [rows[0], rows[2], rows[10], rows[20], rows[30], rows[40], rows[50]]:
        print(json.dumps(row, indent=2))
    print('model mean a_y', np.mean([r['a_y'] for r in rows[:-1]]),
          'actual mean a_y', np.mean([r['a_y_actual'] for r in rows[:-1]]),
          'final v_y model/actual', rows[-1]['v_y'], rows[-1]['v_y_actual'])
    with open(OUT / 'P43J_ACTUAL_FORCE_REPLAY.csv', 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
    with open(OUT / 'P43J_ACTUAL_FORCE_REPLAY.json', 'w') as fh:
        json.dump({'u0': u0.tolist(), 'rows': rows}, fh, indent=2)


if __name__ == '__main__':
    main()
