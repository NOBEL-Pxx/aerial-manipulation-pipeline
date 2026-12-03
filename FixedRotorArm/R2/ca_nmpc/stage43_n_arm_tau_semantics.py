import json, math
import numpy as np
import mujoco
import stage42_audit as a
import stage3_common as c
import stage41_nmpc as s41
import stage3_nmpc as n

ETA = math.radians(-90.0)
ROOT = '/mnt/c/Users/Administrator/Documents/ChatGPT/青苗计划/FixedRotorArm/R2'


def main():
    m, d, aids, fh, adr = a.model_setup()
    arm = m.actuator('arm_motor').id

    # Baseline: all four rotors at their actual initial forces, arm torque zero.
    d.ctrl[arm] = 0.0
    mujoco.mj_forward(m, d)
    f_act = np.array([d.actuator_force[aa] for aa in aids], dtype=float)
    qacc_arm0 = float(d.qacc[6])
    eta = float(d.qpos[7])
    eta_dot = float(d.qvel[6])
    eta_pd = float(n.ARM_KP * (ETA - eta) - n.ARM_KD * eta_dot)

    rows = []
    for label, eta_in in [
        ('reference_angle_as_eta_dd', ETA),
        ('zero_eta_dd', 0.0),
        ('pd_eta_dd', eta_pd),
    ]:
        d.ctrl[arm] = 0.0
        mujoco.mj_forward(m, d)
        tau, M, b, a_b = a.inverse_arm_tau(m, d, eta_in, f_act)
        d.ctrl[arm] = tau
        mujoco.mj_forward(m, d)
        qacc6 = float(d.qacc[6])
        rows.append({
            'case': label,
            'eta_in': float(eta_in),
            'tau_cmd': float(tau),
            'a_b_y': float(a_b[1]),
            'qacc6_after_forward': qacc6,
            'qacc6_minus_eta_in': qacc6 - float(eta_in),
            'arm_force_after_forward': float(d.actuator_force[arm]),
        })

    out = {
        'eta_reference_angle_rad': ETA,
        'eta_state_rad': eta,
        'eta_dot_state': eta_dot,
        'eta_dd_pd': eta_pd,
        'baseline_qacc6_arm_zero': qacc_arm0,
        'f_act': f_act.tolist(),
        'rows': rows,
        'interpretation': (
            'inverse_arm_tau solves M66*a_b = gen6-b6-M[0:6,6]*eta_des and '
            'tau=b6+M[6,0:6]*a_b+M66*eta_des. The argument multiplies the '
            'acceleration-level mass matrix and must be eta_dd, not eta. '
            'At t=0 the PD eta_dd is zero, but C1 passed ETA=-1.5708, '
            'which produced qacc[6] about -1.5708.'
        ),
    }

    with open(ROOT + '/P43N_ARM_TAU_SEMANTICS.json', 'w') as f:
        json.dump(out, f, indent=2)
    print(json.dumps(out, indent=2))


if __name__ == '__main__':
    main()
