import pickle, numpy as np, csv
from stage3_g2 import quat_att_deg

p = '/mnt/c/Users/Administrator/Documents/ChatGPT/青苗计划/FixedRotorArm/R2/R2_STAGE3_FIRST_FAILURE_TRACE.csv'
rows = list(csv.reader(open(p, encoding='utf-8')))
L = pickle.load(open('runs/stage3/G2.pkl', 'rb'))['logs']
t = np.array([l['t'] for l in L])
idx = np.where((t >= 4.349) & (t <= 4.355))[0].tolist()
idx += np.where((t >= 5.495) & (t <= 5.503))[0].tolist()
for i in idx:
    l = L[i]
    pe, pr = l['pe'], l['pe_ref']
    ev = ''
    if abs(l['t'] - 4.351) < 1e-9:
        ev = 'G2_FIRST_ATTITUDE_LIMIT_BREACH'
    if abs(l['t'] - 5.499) < 1e-9:
        ev = 'G2_FIRST_UNINTENDED_CONTACT'
    rows.append([
        'G2_ALTITUDE_CONTACT_FAIL', str(i), f"{l['t']:.3f}",
        *[f"{x:.12g}" for x in pe], *[f"{x:.12g}" for x in pr],
        f"{quat_att_deg(l['q']):.12g}", f"{float(np.linalg.norm(pe - pr)):.12g}",
        str(l['motor_saturation']), f"{float(np.linalg.norm(l['allocation_residual'])):.12g}",
        str(l['nmpc_ok']), ev,
    ])
with open(p, 'w', newline='', encoding='utf-8') as f:
    csv.writer(f).writerows(rows)
print('appended', len(idx), 'rows total', len(rows) - 1)
