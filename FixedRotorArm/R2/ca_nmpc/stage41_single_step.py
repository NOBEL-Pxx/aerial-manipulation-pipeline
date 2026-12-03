import json, math, pickle
import numpy as np, mujoco
import stage3_common as c, stage3_nmpc as n
import stage41_nmpc as s41
from stage3_closed_loop import INDI

R = '/mnt/c/Users/Administrator/Documents/ChatGPT/青苗计划/FixedRotorArm/R2'


def setup(t=0.0):
    m, d = c.load(c.MODEL_STAGE3)
    c.reset(m, d, z=1.0, arm_deg=-90.0)
    fh, _, _ = c.hover_forces(m, d)
    aids = c.rotor_ids(m)
    for i, a in enumerate(aids):
        d.ctrl[a] = fh[i]
        if m.actuator_actadr[a] >= 0:
            d.act[m.actuator_actadr[a]] = fh[i]
    d.ctrl[m.actuator('arm_motor').id] = 0.0
    mujoco.mj_forward(m, d)
    return m, d, aids, fh


def inverse_arm_tau(m, d, eta_des, f_act, body_tau):
    M = np.zeros((m.nv, m.nv)); mujoco.mj_fullM(m, M, d.qM)
    b = np.array(d.qfrc_bias).copy()
    R = c.quat_to_rot(d.qpos[3:7])
    thrust = R @ np.array([0.0, 0.0, float(np.sum(f_act))])
    gen6 = np.array([*thrust, *body_tau])
    a_b = np.linalg.solve(M[0:6, 0:6], gen6 - b[0:6] - M[0:6, 6] * eta_des)
    tau = b[6] + M[6, 0:6] @ a_b + M[6, 6] * eta_des
    return float(np.clip(tau, -n.ARM_TAU_MAX, n.ARM_TAU_MAX)), M, b, a_b


def main():
    m, d, aids, fh = setup()
    x0 = n.qpos_to_state(d)
    p_ref = np.array([0.0, 0.05, 1.0]); eta_ref = math.radians(-90.0)
    M6, b6, m13 = s41.state_mats(m, d)
    opt = s41.NMPC4(use_ee=True)
    r = opt.solve(x0, p_ref, np.array([1, 0, 0, 0]), eta_ref, 0.0, 0.0, 0.0, fh, M6, b6, m13, None)
    print('NMPC ok', r['ok'], 'u0', r['U'][:, 0], 'a_des', r['a_mpc'], 'alpha', r['alpha_mpc'], 'eta_dd', r['eta_ddot_mpc'])
    # inverse dynamics at the current state with measured rotor forces
    f_act = np.array([d.actuator_force[a] for a in aids])
    body_tau = n.H_BODY4[1:4, :] @ f_act
    tau, M, b, a_b = inverse_arm_tau(m, d, float(r['eta_ddot_mpc']), f_act, body_tau)
    print('inverse tau', tau, 'M66', M[6, 6], 'b6', b[6])
    tau_initial = tau
    d.ctrl[m.actuator('arm_motor').id] = tau
    mujoco.mj_forward(m, d)
    print('instant qacc joint', d.qacc[6], 'target', r['eta_ddot_mpc'])
    # one 50 ms NMPC interval with INDI at 500 Hz
    indi = INDI(); indi.reset(d)
    last = {'ok': r['ok'], 'a_mpc': r['a_mpc'], 'alpha_mpc': r['alpha_mpc'],
            'eta_ddot_mpc': r['eta_ddot_mpc'], 'u0': r['U'][:, 0]}
    v0 = np.array(d.qvel[:6]).copy(); eta0 = float(d.qvel[6])
    for k in range(50):
        f_cmd, ilog = indi.step(m, d, last, eta_ref, k * 0.002)
        for i, a in enumerate(aids):
            d.ctrl[a] = float(f_cmd[i])
        fa = np.array([d.actuator_force[a] for a in aids])
        bt = n.H_BODY4[1:4, :] @ fa
        tau, _, _, _ = inverse_arm_tau(m, d, float(r['eta_ddot_mpc']), fa, bt)
        d.ctrl[m.actuator('arm_motor').id] = tau
        mujoco.mj_step(m, d)
        if k in (0, 9, 24, 49):
            print('step', k, 'fcmd', np.round(f_cmd, 3), 'fact', np.round(fa, 3),
                  'sum', round(float(np.sum(fa)), 3), 'qacc', np.round(d.qacc[:3], 3))
    v1 = np.array(d.qvel[:6]).copy(); eta1 = float(d.qvel[6])
    a_actual = (v1[0:3] - v0[0:3]) / 0.05
    alpha_actual = (v1[3:6] - v0[3:6]) / 0.05
    eta_dd_actual = (eta1 - eta0) / 0.05
    print('50ms actual a', a_actual, 'target', r['a_mpc'], 'diff', a_actual - r['a_mpc'])
    print('50ms actual alpha', alpha_actual, 'target', r['alpha_mpc'], 'diff', alpha_actual - r['alpha_mpc'])
    print('50ms actual eta_dd', eta_dd_actual, 'target', r['eta_ddot_mpc'])
    print('state end p', d.qpos[:3], 'q', d.qpos[3:7], 'eta', d.qpos[7])
    out = {'u0': r['U'][:, 0].tolist(), 'a_des': r['a_mpc'].tolist(),
           'alpha_des': r['alpha_mpc'].tolist(), 'eta_dd_des': r['eta_ddot_mpc'],
           'inverse_tau_initial': tau_initial, 'inverse_tau_last': tau, 'a_actual_50ms': a_actual.tolist(),
           'alpha_actual_50ms': alpha_actual.tolist(), 'eta_dd_actual_50ms': eta_dd_actual,
           'p_end': d.qpos[:3].tolist(), 'q_end': d.qpos[3:7].tolist(), 'eta_end': float(d.qpos[7]),
           'u0_sum': float(np.sum(r['U'][0:4, 0])),
           'label': 'STAGE41_SINGLE_STEP_AUDIT'}
    open(R + '/R2_STAGE41_SINGLE_STEP.json', 'w').write(json.dumps(out, indent=2))


main()


