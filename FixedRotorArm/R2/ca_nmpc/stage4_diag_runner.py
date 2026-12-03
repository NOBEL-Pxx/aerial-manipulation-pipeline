import csv
import json
import math
import pickle
import sys
import time
from pathlib import Path

import mujoco
import numpy as np

import stage3_common as c
import stage3_nmpc as n
import stage3_g2 as g2

ROOT = c.ROOT
OUT = ROOT / 'runs' / 'stage4'
OUT.mkdir(parents=True, exist_ok=True)
DUR = 6.0


def dyn_constraint_residual(X, U, fn_hat, fref, ic):
    mx = 0.0
    for k in range(n.N):
        xk = np.array(X[:, k]).ravel()
        uk = np.array(U[:, k]).ravel()
        pred = np.array(g2.rk4_contact(xk, uk, fn_hat, fref, ic)).ravel()
        mx = max(mx, float(np.max(np.abs(np.array(X[:, k + 1]).ravel() - pred))))
    return mx


def run(case):
    if case == 'D1':
        model, data = c.load(c.MODEL_STAGE3)
        reset_arm = 0.0
        constant = True
    elif case == 'D2':
        model, data = c.load(ROOT / 'model' / 'underactuated_arm_stage4_nowall.xml')
        reset_arm = 0.0
        constant = False
    elif case == 'D3':
        model, data = c.load(ROOT / 'model' / 'underactuated_arm_stage4_ideal_actuator.xml')
        reset_arm = 0.0
        constant = False
    else:
        raise ValueError(case)

    c.reset(model, data, z=1.0, arm_deg=reset_arm)
    f_hover, _, _ = c.hover_forces(model, data)
    aids = c.rotor_ids(model)
    for i, aid in enumerate(aids):
        data.ctrl[aid] = f_hover[i]
        aa = int(model.actuator_actadr[aid])
        if aa >= 0:
            data.act[aa] = f_hover[i]
    mujoco.mj_forward(model, data)
    wall_id = model.geom('wall').id if 'wall' in [model.geom(i).name for i in range(model.ngeom)] else None

    mpc = g2.ContactNMPC(use_ee=False)
    est = g2.ForceEstimator()
    est.reset(model, data)
    indi = g2.ContactINDI()
    indi.reset(data)

    logs = []
    prev = None
    last_res = None
    t0 = time.perf_counter()
    nsteps = int(round(DUR * 1000))
    for k in range(nsteps):
        t = k * 0.001
        if k % 10 == 0:
            if constant:
                pb = np.array([0.0, 0.0, 1.0])
                eta_ref = 0.0
                fref = 0.0
                ic = 0.0
            else:
                pb = np.array([g2.base_ref(t), g2.BASE_Y, g2.BASE_Z])
                eta_ref = 0.0
                fref = g2.force_ref(t)
                ic = g2.contact_activation(g2.pe_ref_from_base(pb, eta_ref))
            f_ext, fn_hat_est = est.update(model, data, 0.002)
            x0 = n.qpos_to_state(data)
            r = mpc.solve(x0, pb, eta_ref, max(0.0, fn_hat_est), fref, ic, prev)
            prev = (r['X'], r['U'])
            u0 = r['U'][:, 0]
            xdot = np.array(g2.FD_C(x0, u0, max(0.0, fn_hat_est), fref, ic)).ravel()
            resid = float('nan')
            bound_viol = max(float(np.max(np.maximum(0.0, -u0[0:4]) + np.maximum(0.0, u0[0:4] - 4.0))),
                             max(0.0, abs(float(u0[4])) - n.ETA_MAX))
            nmpc_res = {
                'ok': r['ok'], 'status': r['status'], 'solve_time': r['solve_time'],
                'iters': r['iters'], 'u0': u0, 'a_mpc': xdot[3:6],
                'alpha_mpc': xdot[10:13], 'eta_ddot_mpc': float(xdot[14]),
                'fn_hat': fn_hat_est, 'fref': fref, 'i_c': ic,
                'constraint_resid': resid, 'bound_viol': bound_viol,
            }
            # one-step (10 ms) state prediction residual against the next NMPC sample
            if last_res is not None:
                xpred = last_res['x0'] + 0.01 * last_res['xdot']
                model_res10 = float(np.max(np.abs(x0 - xpred)))
                model_res10_lin = float(np.linalg.norm(x0[3:6] - xpred[3:6]))
            else:
                model_res10 = float('nan')
                model_res10_lin = float('nan')
            last_res = {'x0': x0.copy(), 'xdot': xdot.copy()}
            if k % 1000 == 0:
                print(f'[{case}] t={t:.2f} x={data.qpos[0]:+.4f} z={data.qpos[2]:.4f} '
                      f'ok={r["ok"]} solve={r["solve_time"]:.2f} '
                      f'res={resid:.2e} sat={nmpc_res["u0"]}', flush=True)
        if k % 2 == 0:
            if constant:
                eta_ref = 0.0
            else:
                eta_ref = 0.0
            f_cmd, ilog = indi.step(model, data, nmpc_res, eta_ref, t)
            for i, aid in enumerate(aids):
                data.ctrl[aid] = float(f_cmd[i])
            data.ctrl[model.actuator('arm_motor').id] = float(np.clip(
                n.ARM_KP * (eta_ref - data.qpos[7]) - n.ARM_KD * data.qvel[6],
                -n.ARM_TAU_MAX, n.ARM_TAU_MAX))
        mujoco.mj_step(model, data)
        if k % 2 == 0:
            tlog = t + 0.001
            f_ext, fn_hat_est = est.update(model, data, 0.002)
            if wall_id is None:
                fn_true, cpos = 0.0, None
            else:
                fn_true, cpos = g2.true_contact_force(model, data)
            R = c.quat_to_rot(data.qpos[3:7])
            pe = np.array(data.qpos[0:3]) + R @ np.array(
                [0.05 + 0.205 * math.cos(data.qpos[7]), 0.0,
                 -0.205 * math.sin(data.qpos[7])])
            att = math.degrees(2 * math.acos(min(1.0, abs(float(data.qpos[3])))))
            log = {
                'case': case, 't': tlog,
                'p': np.array(data.qpos[0:3]).copy(),
                'v': np.array(data.qvel[0:3]).copy(),
                'q': np.array(data.qpos[3:7]).copy(),
                'omega': np.array(data.qvel[3:6]).copy(),
                'eta': float(data.qpos[7]), 'eta_dot': float(data.qvel[6]),
                'pe': pe, 'p_ref': pb.copy(),
                'pe_ref': g2.pe_ref_from_base(pb, eta_ref).copy(),
                'eta_ref': eta_ref,
                'att_deg': att,
                'qacc': np.array(data.qacc[0:3]).copy(),
                'qacc_rot': np.array(data.qacc[3:6]).copy(),
                'nmpc_ok': nmpc_res['ok'], 'nmpc_status': nmpc_res['status'],
                'nmpc_solve_time': nmpc_res['solve_time'], 'nmpc_iters': nmpc_res['iters'],
                'u0': nmpc_res['u0'].copy(), 'a_des': nmpc_res['a_mpc'].copy(),
                'alpha_mpc': nmpc_res['alpha_mpc'].copy(),
                'eta_dd_des': nmpc_res['eta_ddot_mpc'],
                'constraint_resid': nmpc_res['constraint_resid'],
                'bound_viol': nmpc_res['bound_viol'],
                'model_res10': model_res10, 'model_res10_lin': model_res10_lin,
                'fn_true': fn_true, 'fn_hat': fn_hat_est, 'f_ext': f_ext.copy(),
                'fref': fref, 'i_c': ic, 'contact': bool(fn_true > 1e-6),
                'arm_tau': float(np.clip(n.ARM_KP * (eta_ref - data.qpos[7]) - n.ARM_KD * data.qvel[6],
                                        -n.ARM_TAU_MAX, n.ARM_TAU_MAX)),
                **ilog,
            }
            logs.append(log)

    arr_t = np.array([r['t'] for r in logs])
    att = np.array([r['att_deg'] for r in logs])
    p = np.array([r['p'] for r in logs])
    sat = np.array([r['motor_saturation'] for r in logs])
    fn = np.array([r['fn_true'] for r in logs])
    res10 = np.array([r['model_res10'] for r in logs])
    nmpc_ok = np.array([r['nmpc_ok'] for r in logs])
    summary = {
        'case': case,
        'label': {'D1': 'CONSTANT_POSITION_REFERENCE_DIAGNOSTIC_ONLY',
                  'D2': 'NO_WALL_COLLISION_DIAGNOSTIC_ONLY',
                  'D3': 'IDEAL_ACTUATOR_DIAGNOSTIC_ONLY'}[case],
        'duration_s': DUR,
        'model': str(model.path if hasattr(model, 'path') else ''),
        'max_att_deg': float(att.max()),
        'first_att_12deg_s': float(arr_t[np.argmax(att >= 12.0)]) if np.any(att >= 12.0) else None,
        'max_abs_x_m': float(np.max(np.abs(p[:, 0] - np.array([r['p_ref'][0] for r in logs]))),
        ),
        'max_abs_z_m': float(np.max(np.abs(p[:, 2] - np.array([r['p_ref'][2] for r in logs]))),
        ),
        'min_z_m': float(p[:, 2].min()),
        'saturation_samples': int(np.sum(sat > 0)),
        'first_saturation_s': float(arr_t[np.argmax(sat > 0)]) if np.any(sat > 0) else None,
        'contact_samples': int(np.sum(fn > 1e-6)),
        'max_fn_n': float(fn.max()),
        'max_model_res10': float(np.nanmax(res10)),
        'nmpc_fail_samples': int(np.sum(~nmpc_ok)),
        'nmpc_calls': int(len(arr_t) / 5),
        'constraint_resid_max': float(np.nanmax(np.array([r['constraint_resid'] for r in logs]))),
        'bound_viol_max': float(np.nanmax(np.array([r['bound_viol'] for r in logs]))),
        'wall_time_s': time.perf_counter() - t0,
    }
    with (OUT / f'{case}.pkl').open('wb') as f:
        pickle.dump({'logs': logs, 'summary': summary}, f)
    with (OUT / f'{case}.json').open('w', encoding='utf-8') as f:
        json.dump(summary, f, indent=2)
    keys = ['t', 'p', 'p_ref', 'v', 'q', 'omega', 'eta', 'eta_ref', 'pe', 'pe_ref',
            'att_deg', 'qacc', 'qacc_rot', 'a_des', 'alpha_mpc', 'eta_dd_des',
            'u0', 'F_des', 'tx_des', 'ty_des', 'tz_des', 'f_raw', 'f_cmd', 'f_actual',
            'fref', 'i_c', 'fn_true', 'fn_hat', 'contact', 'motor_saturation',
            'allocation_residual', 'a_actual', 'alpha_actual', 'a_filtered',
            'alpha_filtered', 'alpha_cmd', 't_cmd', 'b3_des',
            'constraint_resid', 'bound_viol', 'model_res10', 'model_res10_lin',
            'nmpc_ok', 'nmpc_status', 'nmpc_solve_time', 'nmpc_iters']
    def flat(v):
        if isinstance(v, np.ndarray):
            return ','.join(f'{float(x):.9g}' for x in v.ravel())
        return v
    with (OUT / f'{case}_TIMELINE.csv').open('w', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        w.writerow(keys)
        for r in logs:
            w.writerow([flat(r.get(k, '')) for k in keys])
    print(json.dumps(summary, indent=2))
    return summary


if __name__ == '__main__':
    run(sys.argv[1] if len(sys.argv) > 1 else 'D1')
