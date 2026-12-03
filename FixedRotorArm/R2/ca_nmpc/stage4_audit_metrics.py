import json
import pickle
import numpy as np

P = 'runs/stage3/G2.pkl'
d = pickle.load(open(P, 'rb'))
L = d['logs']
t = np.array([x['t'] for x in L])
fn = np.array([x['fn_true'] for x in L])
fh = np.array([x['fn_hat'] for x in L])
fr = np.array([x['fref'] for x in L])
sat = np.array([x['motor_saturation'] for x in L])
nmpc_ok = np.array([x['nmpc_ok'] for x in L])
solve_t = np.array([x['nmpc_solve_time'] for x in L])
ic = np.array([x['i_c'] for x in L])

contact = fn > 1e-6
# episodes: contiguous true runs
starts = np.where(contact & ~np.r_[False, contact[:-1]])[0]
ends = np.where(contact & ~np.r_[contact[1:], False])[0]
episodes = len(starts)
durs = (ends - starts + 1) * 0.002
total = contact.sum() * 0.002
span = t[contact].max() - t[contact].min()
longest = durs.max() if len(durs) else 0.0

hold = (t >= 11.5) & (t <= 14.0)
aligned = (t >= 11.5) & (t <= 14.0) & contact
nohold = (t < 4.0) | ((t > 6.0) & (t < 10.0))

metrics = {
    'contact_episodes_true_force': int(episodes),
    'contact_duration_sum_s': float(total),
    'contact_span_first_last_s': float(span),
    'longest_continuous_contact_s': float(longest),
    'hold_samples': int(hold.sum()),
    'hold_contact_samples': int(aligned.sum()),
    'contact_duty_cycle_hold': float(aligned.sum() / max(1, hold.sum())),
    'force_rmse_hold_all_samples_n': float(np.sqrt(np.mean((fn[hold] - fr[hold]) ** 2))),
    'force_rmse_time_aligned_n': float(np.sqrt(np.mean((fn[aligned] - fr[aligned]) ** 2))),
    'force_estimation_rmse_hold_n': float(np.sqrt(np.mean((fh[hold] - fn[hold]) ** 2))),
    'zero_bias_no_contact_mean_n': float(np.mean(fn[nohold & ~contact])) if np.any(nohold & ~contact) else None,
    'zero_bias_no_contact_std_n': float(np.std(fn[nohold & ~contact])) if np.any(nohold & ~contact) else None,
    'estimator_bias_no_contact_mean_n': float(np.mean(fh[nohold & ~contact])) if np.any(nohold & ~contact) else None,
    'max_rotor_force_n': float(max(max(x['f_actual']) for x in L)),
    'saturation_samples': int((sat > 0).sum()),
    'saturation_fraction': float((sat > 0).sum() / len(L)),
    'actual_nmpc_calls': int(len(t) // 20),
    'nmpc_ok_fraction': float(nmpc_ok.mean()),
    'nmpc_solve_time_mean_s': float(np.mean(solve_t[solve_t > 0])) if np.any(solve_t > 0) else 0.0,
    'nmpc_solve_time_max_s': float(np.max(solve_t)),
    'hold_contact_activation_min': float(ic[hold].min()),
    'hold_contact_activation_mean': float(ic[hold].mean()),
}
print(json.dumps(metrics, indent=2))
with open('/mnt/c/Users/Administrator/Documents/ChatGPT/青苗计划/FixedRotorArm/R2/stage4_metrics_tmp.json', 'w', encoding='utf-8') as f:
    json.dump(metrics, f, indent=2)
