import csv, json, math, os, sys
import numpy as np, mujoco
import stage3_common as c, stage3_nmpc as n
import stage42_audit as a
import stage41_nmpc as s41

ROOT = '/mnt/c/Users/Administrator/Documents/ChatGPT/青苗计划/FixedRotorArm/R2'
OUT = ROOT
ETA = math.radians(-90.0)
P_REF = np.array([0.0, 0.05, 1.0])
PATH = c.ROOT / 'model' / 'underactuated_arm_stage4_nowall.xml'
TSTEP = 0.001
DT_MPC = 0.05


def sample_base(m, d):
    base_id = m.body('base').id
    q = n.qpos_to_state(d)
    return {
        'base_p_x': float(q[0]), 'base_p_y': float(q[1]), 'base_p_z': float(q[2]),
        'base_v_x': float(q[3]), 'base_v_y': float(q[4]), 'base_v_z': float(q[5]),
        'base_xpos_p_x': float(d.xpos[base_id][0]),
        'base_xpos_p_y': float(d.xpos[base_id][1]),
        'base_xpos_p_z': float(d.xpos[base_id][2]),
        'base_q_w': float(q[6]), 'base_q_x': float(q[7]), 'base_q_y': float(q[8]), 'base_q_z': float(q[9]),
        'base_omega_x': float(q[10]), 'base_omega_y': float(q[11]), 'base_omega_z': float(q[12]),
        'base_a_x': float(d.qacc[0]), 'base_a_y': float(d.qacc[1]), 'base_a_z': float(d.qacc[2]),
        'base_alpha_x': float(d.qacc[3]), 'base_alpha_y': float(d.qacc[4]), 'base_alpha_z': float(d.qacc[5]),
        'com_p_x': float(d.subtree_com[base_id][0]),
        'com_p_y': float(d.subtree_com[base_id][1]),
        'com_p_z': float(d.subtree_com[base_id][2]),
        'com_v_x': float(d.subtree_linvel[base_id][0]),
        'com_v_y': float(d.subtree_linvel[base_id][1]),
        'com_v_z': float(d.subtree_linvel[base_id][2]),
        'r_x': float(d.subtree_com[base_id][0] - d.xpos[base_id][0]),
        'r_y': float(d.subtree_com[base_id][1] - d.xpos[base_id][1]),
        'r_z': float(d.subtree_com[base_id][2] - d.xpos[base_id][2]),
        'eta': float(q[13]), 'eta_dot': float(q[14]),
    }


def com_acceleration_from_positions(rows, dt=TSTEP):
    # Second difference of the subtree COM position, in world coordinates.
    for i in range(len(rows)):
        if i == 0:
            for nm in ['x', 'y', 'z']:
                rows[i][f'com_a_{nm}'] = (rows[2][f'com_p_{nm}'] - 2 * rows[1][f'com_p_{nm}'] + rows[0][f'com_p_{nm}']) / dt ** 2
        elif i == len(rows) - 1:
            for nm in ['x', 'y', 'z']:
                rows[i][f'com_a_{nm}'] = (rows[i][f'com_p_{nm}'] - 2 * rows[i - 1][f'com_p_{nm}'] + rows[i - 2][f'com_p_{nm}']) / dt ** 2
        else:
            for nm in ['x', 'y', 'z']:
                rows[i][f'com_a_{nm}'] = (rows[i + 1][f'com_p_{nm}'] - 2 * rows[i][f'com_p_{nm}'] + rows[i - 1][f'com_p_{nm}']) / dt ** 2
    return rows


def xpos_kinematics_from_positions(rows, dt=TSTEP):
    # Base body-frame origin: finite-difference velocity/acceleration from xpos.
    for i in range(len(rows)):
        for nm in ['x', 'y', 'z']:
            if i == 0:
                v = (rows[1][f'base_xpos_p_{nm}'] - rows[0][f'base_xpos_p_{nm}']) / dt
                a = (rows[2][f'base_xpos_p_{nm}'] - 2 * rows[1][f'base_xpos_p_{nm}'] + rows[0][f'base_xpos_p_{nm}']) / dt ** 2
            elif i == len(rows) - 1:
                v = (rows[i][f'base_xpos_p_{nm}'] - rows[i - 1][f'base_xpos_p_{nm}']) / dt
                a = (rows[i][f'base_xpos_p_{nm}'] - 2 * rows[i - 1][f'base_xpos_p_{nm}'] + rows[i - 2][f'base_xpos_p_{nm}']) / dt ** 2
            else:
                v = (rows[i + 1][f'base_xpos_p_{nm}'] - rows[i - 1][f'base_xpos_p_{nm}']) / (2 * dt)
                a = (rows[i + 1][f'base_xpos_p_{nm}'] - 2 * rows[i][f'base_xpos_p_{nm}'] + rows[i - 1][f'base_xpos_p_{nm}']) / dt ** 2
            rows[i][f'base_xpos_v_{nm}'] = v
            rows[i][f'base_xpos_a_{nm}'] = a
    return rows


def write_csv(name, rows):
    if not rows: return
    keys = []
    for r in rows:
        for k in r.keys():
            if k not in keys: keys.append(k)
    with open(os.path.join(OUT, name), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=keys); w.writeheader(); w.writerows(rows)


def main():
    m, d, aids, fh, adr = a.model_setup(PATH)
    x0 = n.qpos_to_state(d)
    M6, b6, m13 = s41.state_mats(m, d)
    opt = s41.NMPC4(use_ee=True)
    r = opt.solve(x0, P_REF, np.array([1, 0, 0, 0]), ETA, 0.0, 0.0, 0.0,
                  fh, M6, b6, m13, None)
    u0 = np.asarray(r['U'][:, 0]).copy()
    f_eff = fh + s41.FIRST_STEP_FORCE_FRACTION * (u0[0:4] - fh)
    qpos0 = np.array(d.qpos).copy()
    qvel0 = np.array(d.qvel).copy()
    print('u0', u0, 'f_eff', f_eff, 'sum', float(f_eff.sum()))

    # C1: frozen-u0 trace, 1 ms samples
    rows = []
    for k in range(51):
        mujoco.mj_subtreeVel(m, d)
        row = sample_base(m, d)
        row['t_s'] = k * TSTEP
        row['f_cmd_sum'] = float(u0[0:4].sum())
        row['f_actual_sum'] = float(np.sum([d.actuator_force[aa] for aa in aids]))
        rows.append(row)
        if k == 50: break
        for i, aa in enumerate(aids):
            d.ctrl[aa] = float(u0[i])
        eta_dd_des = a.arm_pd_eta_dd(ETA, d)
        tau, _, _, _ = a.inverse_arm_tau(m, d, eta_dd_des, np.array([d.actuator_force[aa] for aa in aids]))
        d.ctrl[m.actuator('arm_motor').id] = tau
        mujoco.mj_step(m, d)
    rows = com_acceleration_from_positions(rows)
    rows = xpos_kinematics_from_positions(rows)
    write_csv('P43C_BASE_COM_TRACE.csv', rows)

    # C2: same-time acceleration comparisons
    x50 = np.array(n.qpos_to_state(d))
    base_v0 = x0[3:6].copy()
    base_avg_vel = (x50[3:6] - base_v0) / DT_MPC
    # Use the same 1 ms window for COM acceleration and base qacc averages.
    mid = rows[1:-1]
    base_avg_qacc = np.array([
        np.mean([r['base_a_x'] for r in mid]),
        np.mean([r['base_a_y'] for r in mid]),
        np.mean([r['base_a_z'] for r in mid]),
    ])
    com_avg = np.array([
        np.mean([r['com_a_x'] for r in mid]),
        np.mean([r['com_a_y'] for r in mid]),
        np.mean([r['com_a_z'] for r in mid]),
    ])
    nmpc_avg = np.asarray(r['a_mpc'])
    # NMPC instantaneous derivative under its own first-interval effective force.
    xdot_eff = np.array(s41.FD4_FUN(x0, u0, f_eff, M6, b6, m13, 0.0, 0.0, 0.0)).ravel()
    nmpc_inst = xdot_eff[3:6]

    # Independent static MuJoCo acceleration under constant f_eff at t=0.
    ms = mujoco.MjModel.from_xml_path(str(PATH))
    ds = mujoco.MjData(ms)
    # Reuse the exact initial state from m/d, then set rotor actuator state to f_eff.
    ds.qpos[:] = qpos0; ds.qvel[:] = qvel0
    for i, aa in enumerate(c.rotor_ids(ms)):
        ds.ctrl[aa] = float(f_eff[i])
        if ms.actuator_actadr[aa] >= 0:
            ds.act[ms.actuator_actadr[aa]] = float(f_eff[i])
    ds.ctrl[ms.actuator('arm_motor').id] = 0.0
    mujoco.mj_forward(ms, ds)
    base_static = np.array(ds.qacc[0:3]).copy()
    alpha_static = np.array(ds.qacc[3:6]).copy()
    base_id = ms.body('base').id
    r_vec = np.array(ds.subtree_com[base_id] - ds.xpos[base_id]).copy()
    omega_world = c.quat_to_rot(ds.qpos[3:7]) @ np.array(ds.qvel[3:6])
    alpha_world = c.quat_to_rot(ds.qpos[3:7]) @ np.array(ds.qacc[3:6])
    com_static = (base_static + np.cross(alpha_world, r_vec)
                  + np.cross(omega_world, np.cross(omega_world, r_vec)))

    # C3: independent generalized acceleration from the same M6,b6,m13.
    gen6 = np.zeros(6)
    gen6[0:3] = c.quat_to_rot(x0[6:10]) @ np.array([0.0, 0.0, float(f_eff.sum())])
    gen6[3:6] = n.H_BODY4[1:4, :] @ f_eff
    eta_dd = float(np.array(s41.FD4_FUN(x0, u0, f_eff, M6, b6, m13, 0.0, 0.0, 0.0)).ravel()[14])
    acc6 = np.linalg.solve(M6, gen6 - b6 - m13 * eta_dd)
    qacc_base = np.array(ds.qacc[0:6]).copy()
    gen_res = M6 @ qacc_base + b6 + m13 * eta_dd - gen6

    c2rows = []
    for tag, nmpc, base, com in [
        ('interval_qacc_base', nmpc_avg, base_avg_qacc, com_avg),
        ('interval_velocity_base', nmpc_avg, base_avg_vel, com_avg),
        ('instantaneous_eff', nmpc_inst, base_static, com_static),
    ]:
        row = {'quantity': tag}
        for i, nm in enumerate(['x', 'y', 'z']):
            row[f'nmpc_{nm}'] = float(nmpc[i])
            row[f'base_{nm}'] = float(base[i])
            row[f'com_{nm}'] = float(com[i])
            row[f'res_base_{nm}'] = float(nmpc[i] - base[i])
            row[f'res_com_{nm}'] = float(nmpc[i] - com[i])
        c2rows.append(row)
    write_csv('P43C_ACCELERATION_DECOMPOSITION.csv', c2rows)

    summary = {
        'u0': u0.tolist(), 'f_eff': f_eff.tolist(),
        'base_avg_vel': base_avg_vel.tolist(),
        'base_avg_qacc': base_avg_qacc.tolist(),
        'com_avg': com_avg.tolist(),
        'nmpc_avg': nmpc_avg.tolist(),
        'nmpc_inst_eff': nmpc_inst.tolist(),
        'base_static_eff': base_static.tolist(), 'com_static_eff': com_static.tolist(),
        'M6_norm': float(np.linalg.norm(M6)), 'b6_norm': float(np.linalg.norm(b6)),
        'm13_norm': float(np.linalg.norm(m13)),
        'acc6_independent': acc6.tolist(),
        'qacc_base_static': qacc_base.tolist(),
        'acc6_minus_qacc': (acc6 - qacc_base).tolist(),
        'gen6_residual': gen_res.tolist(),
        'r_vec': r_vec.tolist(),
        'eta_dd': eta_dd,
        'base_com_avg_gap': (base_avg_qacc - com_avg).tolist(),
        'base_vel_com_avg_gap': (base_avg_vel - com_avg).tolist(),
        'base_com_static_gap': (base_static - com_static).tolist(),
        'first_trace': rows[0],
        'last_trace': rows[-1],
        'trace_rows': len(rows),
    }
    with open(os.path.join(OUT, 'P43C_SUMMARY.json'), 'w') as f:
        json.dump(summary, f, indent=2)
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()
