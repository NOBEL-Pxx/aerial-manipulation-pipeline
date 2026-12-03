import csv, json, math, os, sys
import numpy as np

path = sys.argv[1]
rows = list(csv.DictReader(open(path)))
dt = 0.001
out = []
for i in range(1, len(rows) - 1):
    def vec(prefix, j):
        return np.array([float(rows[j][f'{prefix}_{k}']) for k in ['x', 'y', 'z']])
    com = vec('com', i); base = vec('base', i)
    r = com - base
    a_com = (vec('com', i + 1) - 2 * com + vec('com', i - 1)) / dt**2
    a_base = (vec('base', i + 1) - 2 * base + vec('base', i - 1)) / dt**2
    omega = np.array([float(rows[i][f'omega_world_{k}']) for k in ['x', 'y', 'z']])
    alpha = (np.array([float(rows[i + 1][f'omega_world_{k}']) for k in ['x', 'y', 'z']])
             - np.array([float(rows[i - 1][f'omega_world_{k}']) for k in ['x', 'y', 'z']])) / (2 * dt)
    identity = a_base + np.cross(alpha, r) + np.cross(omega, np.cross(omega, r))
    res = a_com - identity
    out.append({'t_s': float(rows[i]['t_s']), 'a_com': a_com.tolist(), 'a_identity': identity.tolist(),
                'res': res.tolist(), 'norm': float(np.linalg.norm(res)),
                'a_com_y': float(a_com[1]), 'a_identity_y': float(identity[1]),
                'res_y': float(res[1])})
print(json.dumps({
    'n': len(out),
    'max_norm': max(x['norm'] for x in out),
    'mean_norm': float(np.mean([x['norm'] for x in out])),
    'max_abs_res_y': max(abs(x['res_y']) for x in out),
    'first': out[0], 'last': out[-1],
}, indent=2))
