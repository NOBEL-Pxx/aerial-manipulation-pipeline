import csv, json, math, os, sys
import numpy as np, mujoco
import stage3_common as c, stage3_nmpc as n
import stage42_audit as a
from stage3_closed_loop import INDI

ROOT = '/mnt/c/Users/Administrator/Documents/ChatGPT/青苗计划/FixedRotorArm/R2'
ETA = math.radians(-90.0)
P_Y = float(sys.argv[1]) if len(sys.argv) > 1 else 0.10
P_REF = np.array([0.0, P_Y, 1.0])
PATH = c.ROOT / 'model' / 'underactuated_arm_stage4_nowall.xml'
TSTEP = 0.001


def sample_state(m, d):
    mujoco.mj_subtreeVel(m, d)
    base_id = m.body('base').id
    R = c.quat_to_rot(d.qpos[3:7])
    omega_local = np.array(d.qvel[3:6]).copy()
    omega_world = R @ omega_local
    return {
        't_s': None,
        'base_x': float(d.xpos[base_id][0]),
        'base_y': float(d.xpos[base_id][1]),
        'base_z': float(d.xpos[base_id][2]),
        'com_x': float(d.subtree_com[base_id][0]),
        'com_y': float(d.subtree_com[base_id][1]),
        'com_z': float(d.subtree_com[base_id][2]),
        'r_x': float(d.subtree_com[base_id][0] - d.xpos[base_id][0]),
        'r_y': float(d.subtree_com[base_id][1] - d.xpos[base_id][1]),
        'r_z': float(d.subtree_com[base_id][2] - d.xpos[base_id][2]),
        'v_base_x': float(d.qvel[0]), 'v_base_y': float(d.qvel[1]), 'v_base_z': float(d.qvel[2]),
        'v_com_x': float(d.subtree_linvel[base_id][0]),
        'v_com_y': float(d.subtree_linvel[base_id][1]),
        'v_com_z': float(d.subtree_linvel[base_id][2]),
        'omega_local_x': float(omega_local[0]),
        'omega_local_y': float(omega_local[1]),
        'omega_local_z': float(omega_local[2]),
        'omega_world_x': float(omega_world[0]),
        'omega_world_y': float(omega_world[1]),
        'omega_world_z': float(omega_world[2]),
        'a_base_qacc_x': float(d.qacc[0]), 'a_base_qacc_y': float(d.qacc[1]),
        'a_base_qacc_z': float(d.qacc[2]),
        'alpha_local_qacc_x': float(d.qacc[3]), 'alpha_local_qacc_y': float(d.qacc[4]),
        'alpha_local_qacc_z': float(d.qacc[5]),
    }


def compute_identity(prev, cur, dt=TSTEP):
    a_base = np.array([cur['v_base_x'] - prev['v_base_x'],
                       cur['v_base_y'] - prev['v_base_y'],
                       cur['v_base_z'] - prev['v_base_z']]) / dt
    a_com = np.array([cur['v_com_x'] - prev['v_com_x'],
                      cur['v_com_y'] - prev['v_com_y'],
                      cur['v_com_z'] - prev['v_com_z']]) / dt
    alpha = np.array([cur['omega_world_x'] - prev['omega_world_x'],
                      cur['omega_world_y'] - prev['omega_world_y'],
                      cur['omega_world_z'] - prev['omega_world_z']]) / dt
    omega = np.array([0.5 * (prev['omega_world_x'] + cur['omega_world_x']),
                      0.5 * (prev['omega_world_y'] + cur['omega_world_y']),
                      0.5 * (prev['omega_world_z'] + cur['omega_world_z'])])
    r = np.array([0.5 * (prev['r_x'] + cur['r_x']),
                  0.5 * (prev['r_y'] + cur['r_y']),
                  0.5 * (prev['r_z'] + cur['r_z'])])
    a_identity = a_base + np.cross(alpha, r) + np.cross(omega, np.cross(omega, r))
    return {
        't_s': cur['t_s'],
        'a_base_fd_x': float(a_base[0]), 'a_base_fd_y': float(a_base[1]), 'a_base_fd_z': float(a_base[2]),
        'a_com_fd_x': float(a_com[0]), 'a_com_fd_y': float(a_com[1]), 'a_com_fd_z': float(a_com[2]),
        'alpha_world_fd_x': float(alpha[0]), 'alpha_world_fd_y': float(alpha[1]), 'alpha_world_fd_z': float(alpha[2]),
        'h_alpha_x': float(np.cross(alpha, r)[0]),
        'h_alpha_y': float(np.cross(alpha, r)[1]),
        'h_alpha_z': float(np.cross(alpha, r)[2]),
        'omega_cross_x': float(np.cross(omega, np.cross(omega, r))[0]),
        'omega_cross_y': float(np.cross(omega, np.cross(omega, r))[1]),
        'omega_cross_z': float(np.cross(omega, np.cross(omega, r))[2]),
        'a_identity_x': float(a_identity[0]), 'a_identity_y': float(a_identity[1]), 'a_identity_z': float(a_identity[2]),
        'residual_x': float(a_com[0] - a_identity[0]),
        'residual_y': float(a_com[1] - a_identity[1]),
        'residual_z': float(a_com[2] - a_identity[2]),
        'residual_norm': float(np.linalg.norm(a_com - a_identity)),
    }


def main():
    m, d, aids, fh, adr = a.model_setup(PATH)
    x0, r = a.solve_nmpc(m, d, p_ref=P_REF, eta_ref=ETA, use_ee=True)
    u0 = np.asarray(r['U'][:, 0]).copy()
    indi = INDI(); indi.reset(d)
    last = {'ok': r['ok'], 'a_mpc': r['a_mpc'].copy(),
            'alpha_mpc': r['alpha_mpc'].copy(), 'eta_ddot_mpc': 0.0,
            'u0': u0.copy()}
    raw = []
    prev = None
    for k in range(51):
        s = sample_state(m, d)
        s['t_s'] = k * TSTEP
        if prev is not None:
            s.update(compute_identity(prev, s))
        raw.append(s)
        prev = sample_state(m, d)
        prev['t_s'] = k * TSTEP
        if k == 50:
            break
        do = (k % 2 == 0)
        if do:
            f_cmd, ilog = indi.step(m, d, last, ETA, k * TSTEP)
            for i, aa in enumerate(aids):
                d.ctrl[aa] = float(f_cmd[i])
        fa = np.array([d.actuator_force[aa] for aa in aids])
        tau, _, _, _ = a.inverse_arm_tau(m, d, 0.0, fa)
        d.ctrl[m.actuator('arm_motor').id] = tau
        mujoco.mj_step(m, d)

    a.write_csv('R2_STAGE43_B_COM_IDENTITY_{:+.2f}.csv'.format(P_Y), raw)
    rows = [x for x in raw if 'residual_norm' in x]
    summary = {
        'p_ref': P_REF.tolist(), 'u0': u0.tolist(), 'alpha_des_x': float(r['alpha_mpc'][0]),
        'n_samples': len(rows),
        'max_residual_norm': float(max(x['residual_norm'] for x in rows)),
        'mean_residual_norm': float(np.mean([x['residual_norm'] for x in rows])),
        'max_residual_y': float(max(abs(x['residual_y']) for x in rows)),
        'first': rows[0] if rows else None,
        'last': rows[-1] if rows else None,
        'r_mean': {
            'x': float(np.mean([x['r_x'] for x in raw])),
            'y': float(np.mean([x['r_y'] for x in raw])),
            'z': float(np.mean([x['r_z'] for x in raw])),
        },
    }
    with open(os.path.join(ROOT, 'R2_STAGE43_B_COM_IDENTITY_{:+.2f}.json'.format(P_Y)), 'w') as f:
        json.dump(summary, f, indent=2)
    print(json.dumps(summary, indent=2))


main()
