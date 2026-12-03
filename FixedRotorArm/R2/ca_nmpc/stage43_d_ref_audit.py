import json, math
import numpy as np
import mujoco

import stage3_common as c
import stage3_nmpc as n
import stage42_audit as a
import stage41_nmpc as s41

PATH = c.ROOT / 'model' / 'underactuated_arm_stage4_nowall.xml'
ETA = math.radians(-90.0)


def jac_body(m, d, bid):
    jp = np.zeros((3, m.nv))
    jr = np.zeros((3, m.nv))
    mujoco.mj_jacBody(m, d, jp, jr, bid)
    return jp, jr


def jac_com(m, d, bid):
    jp = np.zeros((3, m.nv))
    try:
        mujoco.mj_jacSubtreeCom(m, d, jp, bid)
        return jp, 'mj_jacSubtreeCom'
    except Exception as e:
        return None, f'ERROR:{e}'


def refs(m, d):
    bid = m.body('base').id
    out = {
        'qpos_xyz': d.qpos[0:3].tolist(),
        'qvel_xyz': d.qvel[0:3].tolist(),
        'xpos_base': d.xpos[bid].tolist(),
        'xquat_base': d.xquat[bid].tolist(),
        'subtree_com': d.subtree_com[bid].tolist(),
        'subtree_linvel': d.subtree_linvel[bid].tolist(),
        'cvel_base': d.cvel[bid].tolist(),
        'qpos_minus_xpos': (d.qpos[0:3] - d.xpos[bid]).tolist(),
        'com_minus_xpos': (d.subtree_com[bid] - d.xpos[bid]).tolist(),
    }
    if hasattr(d, 'xanchor'):
        out['xanchor_base'] = d.xanchor[bid].tolist()
        out['qpos_minus_xanchor'] = (d.qpos[0:3] - d.xanchor[bid]).tolist()
    return out


def run_open_loop_50ms(m, d, aids, u0):
    for i, aa in enumerate(aids):
        d.ctrl[aa] = float(u0[i])
    for k in range(50):
        eta_dd_des = a.arm_pd_eta_dd(ETA, d)
        tau, _, _, _ = a.inverse_arm_tau(m, d, eta_dd_des, np.array([d.actuator_force[aa] for aa in aids]))
        d.ctrl[m.actuator('arm_motor').id] = tau
        mujoco.mj_step(m, d)
    mujoco.mj_forward(m, d)
    mujoco.mj_subtreeVel(m, d)
    return d


def main():
    m, d, aids, fh, adr = a.model_setup(PATH)
    bid = m.body('base').id
    jid = int(m.body_jntadr[bid])
    # Reconstruct the exact frozen u0 used by P43-C (first NMPC input).
    x0 = n.qpos_to_state(d)
    M6, b6, m13 = s41.state_mats(m, d)
    opt = s41.NMPC4(use_ee=True)
    r = opt.solve(x0, np.array([0.0, 0.05, 1.0]), np.array([1, 0, 0, 0]), ETA, 0.0, 0.0, 0.0,
                  fh, M6, b6, m13, None)
    u0 = np.asarray(r['U'][:, 0]).copy()
    print('u0', u0, 'sum', float(u0[:4].sum()))
    print('MODEL')
    print('body_pos', m.body_pos[bid])
    print('body_ipos', m.body_ipos[bid])
    print('body_iquat', m.body_iquat[bid])
    print('body_mass', m.body_mass[bid])
    print('jnt_type', int(m.jnt_type[jid]), 'jnt_pos', m.jnt_pos[jid], 'jnt_axis', m.jnt_axis[jid])
    print('qposadr', int(m.jnt_qposadr[jid]), 'dofadr', int(m.jnt_dofadr[jid]))
    print('qpos0', m.qpos0[:10])

    # Initial reference values and Jacobians.
    mujoco.mj_forward(m, d)
    init = refs(m, d)
    jp, jr = jac_body(m, d, bid)
    jpc, jpc_src = jac_com(m, d, bid)
    print('INIT', json.dumps(init, indent=2))
    print('J_body translation block')
    print(jp[:, :6])
    print('J_com source', jpc_src)
    if jpc is not None:
        print('J_com translation block')
        print(jpc[:, :6])
        print('J_com*qvel', (jpc @ d.qvel).tolist())
        print('subtree_linvel', d.subtree_linvel[bid].tolist())

    # Finite-difference qpos -> xpos mapping at initial state.
    qsave = d.qpos.copy()
    qvsave = d.qvel.copy()
    x0 = d.xpos[bid].copy()
    eps = 1e-6
    d.qpos[0] += eps
    mujoco.mj_forward(m, d)
    dx = d.xpos[bid] - x0
    d.qpos[:] = qsave
    d.qvel[:] = qvsave
    mujoco.mj_forward(m, d)
    print('d xpos / d qpos_x', (dx / eps).tolist())
    print('xpos shift', dx.tolist())

    # Run frozen u0 for 50 ms; final reference values.
    run_open_loop_50ms(m, d, aids, u0)
    final = refs(m, d)
    jp_f, jr_f = jac_body(m, d, bid)
    jpc_f, jpc_src_f = jac_com(m, d, bid)
    print('FINAL', json.dumps(final, indent=2))
    print('J_body_f translation block')
    print(jp_f[:, :6])
    if jpc_f is not None:
        print('J_com_f translation block')
        print(jpc_f[:, :6])
        print('J_com_f*qvel', (jpc_f @ d.qvel).tolist())
        print('subtree_linvel_f', d.subtree_linvel[bid].tolist())

    # Save machine-readable audit.
    out = {
        'u0': u0.tolist(),
        'model': {
            'body_pos': m.body_pos[bid].tolist(),
            'body_ipos': m.body_ipos[bid].tolist(),
            'body_iquat': m.body_iquat[bid].tolist(),
            'body_mass': float(m.body_mass[bid]),
            'jnt_type': int(m.jnt_type[jid]),
            'jnt_pos': m.jnt_pos[jid].tolist(),
            'jnt_axis': m.jnt_axis[jid].tolist(),
            'qposadr': int(m.jnt_qposadr[jid]),
            'dofadr': int(m.jnt_dofadr[jid]),
            'qpos0': m.qpos0.tolist(),
        },
        'initial': init,
        'final': final,
        'jac_body_translation_block': jp[:, :6].tolist(),
        'jac_com_source': jpc_src,
        'jac_com_translation_block': None if jpc is None else jpc[:, :6].tolist(),
        'qpos_x_perturb_dxpos': dx.tolist(),
        'qpos_x_perturb_ratio': (dx / eps).tolist(),
        'final_jac_body_translation_block': jp_f[:, :6].tolist(),
        'final_jac_com_source': jpc_src_f,
        'final_jac_com_translation_block': None if jpc_f is None else jpc_f[:, :6].tolist(),
        'final_jac_com_qvel': None if jpc_f is None else (jpc_f @ d.qvel).tolist(),
    }
    path = c.ROOT.parent / 'P43C_REFERENCE_AUDIT.json'
    path.write_text(json.dumps(out, indent=2), encoding='utf-8')
    print('WROTE', path)


if __name__ == '__main__':
    main()
