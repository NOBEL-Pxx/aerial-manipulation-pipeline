import csv
import hashlib
import json
import math
import pickle
import time
from pathlib import Path

import mujoco
import numpy as np

import stage3_common as c
import stage3_nmpc as n
import stage3_g2 as g2
import stage4_nmpc as s4

OUT = c.ROOT / 'runs' / 'stage4'
OUT.mkdir(parents=True, exist_ok=True)
ROOT = Path(__file__).resolve().parent.parent
SURFACE_CENTER = np.array([0.29, 0.0, 1.0])
N_CONTACT = np.array([1.0, 0.0, 0.0])


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for chunk in iter(lambda: f.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest()


class Stage4ForceEstimator:
    """Multibody momentum residual, Eq (11)-style, corrected outward normal."""

    def __init__(self):
        self.filter = n.Filter2(3.0)
        self.last = np.zeros(3)

    def reset(self, model, data):
        f_ext, _ = self.raw(model, data)
        self.filter.reset(f_ext)

    def raw(self, model, data):
        aids = c.rotor_ids(model)
        f_act = np.array([data.actuator_force[a] for a in aids])
        R = c.quat_to_rot(data.qpos[3:7])
        a_spec_w = np.array(data.qacc[0:3]) - np.array([0.0, 0.0, -n.G])
        alpha_b = np.array(data.qacc[3:6])
        eta_dd = float(data.qacc[6])
        M6, b6, m13 = s4.state_mats(model, data)
        arm_force = float(data.actuator_force[model.actuator('arm_motor').id])
        gen6 = np.concatenate((R @ np.array([0.0, 0.0, float(np.sum(f_act))]),
                               n.H_BODY4[1:4, :] @ f_act))
        res6 = M6 @ np.concatenate((a_spec_w, alpha_b)) + m13 * eta_dd - gen6
        return res6[0:3], res6

    def update(self, model, data, dt):
        f_ext_raw, res6 = self.raw(model, data)
        f_ext = self.filter.update(f_ext_raw, dt)
        return f_ext, float(np.dot(f_ext, N_CONTACT)), res6


def contact_activation4(pe_ref):
    d = float(np.dot(SURFACE_CENTER - pe_ref, N_CONTACT))
    return g2.smoothstep((d + g2.W_T) / g2.W_T)


def true_contact_force(model, data):
    wall = model.geom('wall').id
    total = 0.0
    last_pos = None
    for i in range(data.ncon):
        con = data.contact[i]
        if con.geom1 == wall or con.geom2 == wall:
            six = np.zeros(6)
            mujoco.mj_contactForce(model, data, i, six)
            total += max(0.0, float(six[0]))
            last_pos = np.array(con.pos).copy()
    return total, last_pos


def quat_att_deg(q):
    return math.degrees(2 * math.acos(min(1.0, max(0.0, abs(float(q[0])))))


def run():
    model, data = c.load(c.MODEL_STAGE3)
    c.reset(model, data, z=g2.BASE_Z, arm_deg=0.0)
    f_hover, _, _ = c.hover_forces(model, data)
    aids = c.rotor_ids(model)
    for i, aid in enumerate(aids):
        data.ctrl[aid] = f_hover[i]
        aa = int(model.actuator_actadr[aid])
        if aa >= 0:
            data.act[aa] = f_hover[i]
    mujoco.mj_forward(model, data)

    mpc = s4.NMPC4(use_ee=True)
    est = Stage4ForceEstimator()
    est.reset(model, data)
    il = g2.ContactINDI()
    il.reset(data)

    logs = []
    prev = None
    nmpc_res = None
    last = {'ok': True, 'status': 'NOT_CALLED', 'solve_time': 0.0, 'iters': 0}
    t0 = time.perf_counter()
    nsteps = int(round(g2.T_END * 1000))
    consecutive_fail = 0
    solve_count = 0
    for k in range(nsteps):
        t = k * 0.001
        if k % 10 == 0:
            pb = np.array([g2.base_ref(t), g2.BASE_Y, g2.BASE_Z])
            eta_ref = 0.0
            pe_r = g2.pe_ref_from_base(pb, eta_ref)
            i_c = contact_activation4(pe_r)
            fref = g2.force_ref(t)
            x0 = n.qpos_to_state(data)
            f_ext, fn_hat, _ = est.update(model, data, 0.002)
            f_meas = np.array([data.actuator_force[a] for a in aids])
            M6, b6, m13 = s4.state_mats(model, data)
            r = mpc.solve(x0, pb, np.array([1.0, 0.0, 0.0, 0.0]), eta_ref,
                          fn_hat, fref, i_c, f_meas, M6, b6, m13, prev)
            prev = (r['X'], r['U'], r['F'])
            solve_count += 1
            last = {'ok': r['ok'], 'status': r['status'], 'solve_time': r['solve_time'],
                    'iters': r['iters'], 'u0': r['U'][:, 0], 'a_mpc': r['a_mpc'].copy(),
                    'alpha_mpc': r['alpha_mpc'].copy(), 'eta_ddot_mpc': r['eta_ddot_mpc'],
                    'x1': r['X'][:, 1].copy(), 'f0': r['F'][:, 0].copy()}
            nmpc_res = {'ok': r['ok'], 'status': r['status'], 'solve_time': r['solve_time'],
                        'iters': r['iters'], 'u0': r['U'][:, 0].copy(),
                        'a_mpc': r['a_mpc'].copy(), 'alpha_mpc': r['alpha_mpc'].copy(),
                        'eta_ddot_mpc': r['eta_ddot_mpc']}
            consecutive_fail = 0 if r['ok'] else consecutive_fail + 1
            if k % 1000 == 0:
                print(f'[G2] t={t:.2f} x={data.qpos[0]:+.4f} z={data.qpos[2]:.4f} '
                      f'att={quat_att_deg(data.qpos[3:7]):.2f} fn={fn_hat:.3f} '
                      f'pe={pe_r[0]:.3f} ic={i_c:.2f} ok={r["ok"]} '
                      f'solve={r["solve_time"]:.2f} it={r["iters"]}', flush=True)
            if consecutive_fail >= 3:
                print(f'[G2] abort: three consecutive solver failures at {t:.3f}', flush=True)
                break
        if k % 2 == 0:
            pb = np.array([g2.base_ref(t), g2.BASE_Y, g2.BASE_Z])
            eta_ref = 0.0
            if nmpc_res is None:
                nmpc_res = {'a_mpc': np.zeros(3), 'alpha_mpc': np.zeros(3),
                            'eta_ddot_mpc': 0.0, 'u0': np.zeros(5)}
            f_cmd, ilog = il.step(model, data, nmpc_res, eta_ref, t)
            for i, aid in enumerate(aids):
                data.ctrl[aid] = float(f_cmd[i])
            data.ctrl[model.actuator('arm_motor').id] = float(np.clip(
                n.ARM_KP * (eta_ref - data.qpos[7]) - n.ARM_KD * data.qvel[6],
                -n.ARM_TAU_MAX, n.ARM_TAU_MAX))
        mujoco.mj_step(model, data)
        if k % 2 == 0:
            pb = np.array([g2.base_ref(t + 0.001), g2.BASE_Y, g2.BASE_Z])
            eta_ref = 0.0
            pe_r = g2.pe_ref_from_base(pb, eta_ref)
            f_ext, fn_hat, res6 = est.update(model, data, 0.002)
            fn_true, cpos = true_contact_force(model, data)
            R = c.quat_to_rot(data.qpos[3:7])
            pe = np.array(data.qpos[0:3]) + R @ np.array(
                [0.05 + 0.205 * math.cos(data.qpos[7]), 0.0,
                 -0.205 * math.sin(data.qpos[7])])
            x_now = n.qpos_to_state(data)
            pred_err = float(np.linalg.norm(last.get('x1', x_now)[0:3] - x_now[0:3]))
            log = {
                't': t + 0.001, 'p_ref': pb.copy(), 'pe_ref': pe_r.copy(),
                'p': np.array(data.qpos[0:3]).copy(), 'pe': pe.copy(),
                'v': np.array(data.qvel[0:3]).copy(), 'q': np.array(data.qpos[3:7]).copy(),
                'omega': np.array(data.qvel[3:6]).copy(), 'eta': float(data.qpos[7]),
                'eta_dot': float(data.qvel[6]),
                'nmpc_ok': last['ok'], 'nmpc_status': last['status'],
                'nmpc_solve_time': last['solve_time'], 'nmpc_iters': last['iters'],
                'u0': np.array(last.get('u0', np.zeros(5))).copy(),
                'a_mpc': np.array(last.get('a_mpc', np.zeros(3))).copy(),
                'alpha_mpc': np.array(last.get('alpha_mpc', np.zeros(3))).copy(),
                'a_des': np.array(last.get('a_mpc', np.zeros(3))).copy(),
                'alpha_cmd': np.array(ilog['alpha_cmd']).copy(),
                'x_pred1': np.array(last.get('x1', x_now)).copy(),
                'x_actual': x_now.copy(), 'pred_pos_err_10ms': pred_err,
                'fn_true': fn_true, 'f_ext': f_ext.copy(), 'fn_hat': fn_hat,
                'fref': g2.force_ref(t + 0.001), 'i_c': contact_activation4(pe_r),
                'contact': bool(fn_true > 1e-6),
                'contact_pos': None if cpos is None else cpos.copy(),
                **ilog,
            }
            logs.append(log)

    tarr = np.array([r['t'] for r in logs])
    fn_true = np.array([r['fn_true'] for r in logs])
    fn_hat = np.array([r['fn_hat'] for r in logs])
    fref = np.array([r['fref'] for r in logs])
    pe = np.array([r['pe'] for r in logs])
    pe_ref = np.array([r['pe_ref'] for r in logs])
    att = np.array([quat_att_deg(r['q']) for r in logs])
    fmax = np.array([np.max(r['f_actual']) for r in logs])
    mpc_ok = np.array([r['nmpc_ok'] for r in logs])
    contact = np.array([r['contact'] for r in logs])
    sat = np.array([r['motor_saturation'] for r in logs])
    hold = (tarr >= 11.5) & (tarr <= 14.0)
    contact_hold = hold & contact
    force_err_all = fn_true[hold] - fref[hold]
    force_rmse_all = float(np.sqrt(np.mean(force_err_all ** 2)))
    force_rmse_aligned = float(np.sqrt(np.mean((fn_true[contact_hold] - fref[contact_hold]) ** 2))) if contact_hold.any() else float('nan')
    est_err_all = fn_hat[hold] - fn_true[hold]
    est_rmse_hold = float(np.sqrt(np.mean(est_err_all ** 2)))
    duty_hold = float(np.sum(contact_hold) / max(1, np.sum(hold)))
    pe_err = np.linalg.norm(pe - pe_ref, axis=1)
    pe_rmse = float(np.sqrt(np.mean(pe_err[hold] ** 2)))
    max_pos = float(np.max(pe_err))
    max_att = float(np.max(att))
    max_f = float(np.max(fmax))
    max_fn = float(np.max(fn_true))
    contact_samples = int(np.sum(contact))
    contact_duration = float(contact_samples * 0.002)
    contact_times = tarr[contact]
    first_contact = float(contact_times[0]) if contact_times.size else None
    last_contact = float(contact_times[-1]) if contact_times.size else None
    post = tarr >= 15.0
    recontact = 0
    in_contact = False
    for val in contact[post]:
        if val and not in_contact:
            recontact += 1
        in_contact = bool(val)
    release_mask = (tarr >= 18.0) & (tarr <= 20.0)
    release_force_max = float(np.max(fn_true[release_mask])) if np.any(release_mask) else float('nan')
    release_contact_samples = int(np.sum(contact[release_mask]))
    finite = bool(np.all(np.isfinite(pe)) and np.all(np.isfinite(fn_true)) and np.all(np.isfinite(fn_hat)))
    div = bool(max_pos > 0.5 or max_att > 60.0 or not finite)
    solver_fail = int(np.sum(~mpc_ok))
    solver_fail_pct = 100.0 * solver_fail / max(1, len(mpc_ok))
    sat_samples = int(np.sum(sat > 0))
    max_sat = int(np.max(sat)) if sat.size else 0

    contact_est_pass = bool(est_rmse_hold <= 0.30 and finite and contact_samples > 100)
    force_track_pass = bool(force_rmse_all <= 0.30 and 0.65 <= float(np.mean(fn_true[contact_hold])) <= 1.35
                            and max_f <= 4.01 and finite)
    release_pass = bool(release_force_max <= 0.05 and release_contact_samples == 0
                        and recontact == 0 and not div)
    full_pass = bool(contact_est_pass and force_track_pass and release_pass
                     and solver_fail_pct < 5.0 and max_att <= 12.0)

    gates = {
        'CONTACT_ESTIMATION_PASS': contact_est_pass,
        'FORCE_TRACKING_PASS': force_track_pass,
        'CONTACT_RELEASE_PASS': release_pass,
        'FULL_G2_TASK_PASS': full_pass,
    }
    earliest = 'NONE'
    if not contact_est_pass:
        earliest = 'CONTACT_ESTIMATION_PASS'
    if not force_track_pass:
        earliest = earliest if earliest != 'NONE' else 'FORCE_TRACKING_PASS'
    if max_att > 12.0:
        earliest = 'ATTITUDE_BOUND_12DEG'
    if solver_fail_pct >= 5.0:
        earliest = 'NMPC_SOLVER'
    # event phase, from actual contact evidence
    phase = 'UNKNOWN'
    if first_contact is None:
        phase = 'APPROACH'
    elif first_contact < 10.0:
        phase = 'CONTACT_ONSET'
    elif not full_pass and contact_hold.any() and not force_track_pass:
        phase = 'HOLD'
    elif not release_pass:
        phase = 'RELEASE'
    if not full_pass and phase == 'UNKNOWN':
        phase = 'APPROACH'

    summary = {
        'task': 'G2_STAGE4_REPAIRED_FULL_METHOD',
        'label': 'STAGE4_REPAIR_FULL_EE_COST',
        'scenario': 'same frozen G2 wall, 1 N, 20 s, actuator 0-4 N',
        'duration_s': g2.T_END, 'pass': full_pass,
        **gates,
        'EARLIEST_FAILED_GATE': earliest,
        'FAILURE_PHASE': phase,
        'FORCE_RMSE_TIME_ALIGNED': force_rmse_aligned,
        'FORCE_RMSE_HOLD_ALL_SAMPLES': force_rmse_all,
        'FORCE_ESTIMATION_RMSE_HOLD': est_rmse_hold,
        'CONTACT_DUTY_CYCLE_HOLD': duty_hold,
        'mean_force_hold_n': float(np.mean(fn_true[contact_hold])) if contact_hold.any() else float('nan'),
        'ee_pos_rmse_hold_m': pe_rmse,
        'max_ee_pos_err_m': max_pos,
        'max_att_deg': max_att,
        'max_rotor_force_n': max_f,
        'MAX_CONTACT_FORCE_N': max_fn,
        'MAX_ACTUATOR_SATURATION': max_sat,
        'MAX_ACTUATOR_SATURATION_SAMPLES': sat_samples,
        'ACTUAL_NMPC_SOLVE_COUNT': int(solve_count),
        'nmpc_fail_samples': solver_fail,
        'nmpc_fail_pct': solver_fail_pct,
        'contact_duration_s': contact_duration,
        'CONTACT_EPISODES': None,
        'first_contact_s': first_contact, 'last_contact_s': last_contact,
        'LONGEST_CONTINUOUS_CONTACT_S': None,
        'recontact_after_release': recontact,
        'release_force_max_n': release_force_max,
        'release_contact_samples': release_contact_samples,
        'all_finite': finite, 'diverged': div,
        'wall_time_s': time.perf_counter() - t0,
        'thresholds': {
            'estimate_rmse_n': 0.30, 'force_rmse_n': 0.30,
            'force_mean_n': [0.65, 1.35], 'max_att_deg': 12.0,
            'max_rotor_force_n': 4.0, 'release_force_max_n': 0.05,
            'nmpc_fail_pct': 5.0,
        },
        'model_sha256': sha256_file(c.MODEL_STAGE3),
        'source_sha256': {
            'stage4_g2.py': sha256_file(Path(__file__)),
            'stage4_nmpc.py': sha256_file(c.ROOT / 'stage4_nmpc.py'),
            'stage3_nmpc.py': sha256_file(c.ROOT / 'stage3_nmpc.py'),
            'stage3_common.py': sha256_file(c.ROOT / 'stage3_common.py'),
        },
    }
    # contact episodes
    ep = 0
    longest = 0.0
    cur = 0.0
    in_c = False
    for val in contact:
        if val:
            cur += 0.002
            if not in_c:
                ep += 1
            in_c = True
            longest = max(longest, cur)
        else:
            if in_c:
                cur = 0.0
            in_c = False
    summary['CONTACT_EPISODES'] = int(ep)
    summary['LONGEST_CONTINUOUS_CONTACT_S'] = float(longest)

    with (OUT / 'G2.pkl').open('wb') as f:
        pickle.dump({'logs': logs, 'summary': summary}, f)
    with (OUT / 'G2.json').open('w', encoding='utf-8') as f:
        json.dump(summary, f, indent=2)
    with (OUT / 'G2_FORCE_TRACE.csv').open('w', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        w.writerow(['time_s', 'fn_true_n', 'fn_hat_n', 'fref_n', 'pe_x_m', 'pe_ref_x_m',
                    'att_deg', 'contact', 'motor_saturation'])
        for r in logs:
            w.writerow([r['t'], r['fn_true'], r['fn_hat'], r['fref'], r['pe'][0],
                        r['pe_ref'][0], quat_att_deg(r['q']), int(r['contact']),
                        r['motor_saturation']])
    print(json.dumps(summary, indent=2))
    return summary


if __name__ == '__main__':
    run()
