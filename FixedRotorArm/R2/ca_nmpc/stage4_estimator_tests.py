import json
import math
import time
from pathlib import Path

import mujoco
import numpy as np

import stage3_common as c
import stage3_nmpc as n

MODEL = c.ROOT / 'model' / 'underactuated_arm_stage4_nowall.xml'
N_CONTACT = np.array([1.0, 0.0, 0.0])  # wall reaction on robot; +x for wall at x=0.30
TAU = 0.05


class Estimator4:
    def __init__(self):
        self.filter = n.Filter2(3.0)
        self.init = False

    def reset(self, model, data):
        R = c.quat_to_rot(data.qpos[3:7])
        f_act = np.array([data.actuator_force[a] for a in c.rotor_ids(model)])
        a_spec_b = R.T @ (np.array(data.qacc[0:3]) - np.array([0.0, 0.0, -n.G]))
        ext_b = n.M_TOTAL * a_spec_b - np.array([0.0, 0.0, float(np.sum(f_act))])
        self.filter.reset(R @ ext_b)
        self.init = True

    def update(self, model, data, dt):
        R = c.quat_to_rot(data.qpos[3:7])
        f_act = np.array([data.actuator_force[a] for a in c.rotor_ids(model)])
        a_spec_b = R.T @ (np.array(data.qacc[0:3]) - np.array([0.0, 0.0, -n.G]))
        a_spec_f = self.filter.update(a_spec_b, dt)
        ext_b = n.M_TOTAL * a_spec_f - np.array([0.0, 0.0, float(np.sum(f_act))])
        f_ext = R @ ext_b
        return f_ext, float(np.dot(f_ext, N_CONTACT))


def base_scene(arm_deg=0.0):
    model = mujoco.MjModel.from_xml_path(str(MODEL))
    data = mujoco.MjData(model)
    c.reset(model, data, z=1.0, arm_deg=arm_deg)
    f_hover, _, _ = c.hover_forces(model, data)
    aids = c.rotor_ids(model)
    for i, aid in enumerate(aids):
        data.ctrl[aid] = f_hover[i]
        aa = int(model.actuator_actadr[aid])
        if aa >= 0:
            data.act[aa] = f_hover[i]
    mujoco.mj_forward(model, data)
    return model, data, aids


def simulate(name, duration=1.2, ext_fn=None, arm_fn=None, rotor_fn=None, freeze_base=False):
    model, data, aids = base_scene()
    f_base = np.array([data.ctrl[a] for a in aids])
    # estimator with Stage 3 sign and corrected sign, both fed the same states
    est3 = n.Filter2(3.0)
    est4 = Estimator4()
    R = c.quat_to_rot(data.qpos[3:7])
    f_act = np.array([data.actuator_force[a] for a in aids])
    a_spec_b = R.T @ (np.array(data.qacc[0:3]) - np.array([0.0, 0.0, -n.G]))
    ext_b = n.M_TOTAL * a_spec_b - np.array([0.0, 0.0, float(np.sum(f_act))])
    est3.reset(R @ ext_b)
    est4.reset(model, data)
    rec = []
    nsteps = int(round(duration * 1000))
    for k in range(nsteps):
        t = k * 0.001
        if ext_fn is not None:
            f = ext_fn(t)
            data.xfrc_applied[:] = 0.0
            data.xfrc_applied[model.body('base').id, 0:3] = f
        if arm_fn is not None:
            data.ctrl[model.actuator('arm_motor').id] = arm_fn(t)
        if rotor_fn is not None:
            d = rotor_fn(t)
            for i, aid in enumerate(aids):
                data.ctrl[aid] = f_base[i] + d[i]
        mujoco.mj_step(model, data)
        if k % 2 == 0:
            R = c.quat_to_rot(data.qpos[3:7])
            f_act = np.array([data.actuator_force[a] for a in aids])
            a_spec_b = R.T @ (np.array(data.qacc[0:3]) - np.array([0.0, 0.0, -n.G]))
            a_spec_f3 = est3.update(a_spec_b, 0.002)
            ext_b3 = n.M_TOTAL * a_spec_f3 - np.array([0.0, 0.0, float(np.sum(f_act))])
            f_ext3 = R @ ext_b3
            f_ext4, fn4 = est4.update(model, data, 0.002)
            rec.append({
                't': t + 0.001,
                'fn_stage3_sign': float(np.dot(f_ext3, np.array([-1.0, 0.0, 0.0]))),
                'fn_fixed_sign': fn4,
                'f_ext_fixed': f_ext4.tolist(),
                'qacc': np.array(data.qacc[0:3]).tolist(),
                'thrust_n': float(np.sum(f_act)),
            })
    return {'name': name, 'duration_s': duration, 'records': rec}


def stats(rec, t0, t1, key):
    vals = [r[key] for r in rec if t0 <= r['t'] <= t1]
    return {'mean': float(np.mean(vals)), 'std': float(np.std(vals)),
            'min': float(np.min(vals)), 'max': float(np.max(vals))}


def main():
    out = {}
    # 1. no-contact free flight with hover trim
    r1 = simulate('no_contact_free_flight')
    out['no_contact_free_flight'] = stats(r1['records'], 0.3, 1.1, 'fn_fixed_sign')
    # 2. known static +1 N at base
    r2 = simulate('static_1n', ext_fn=lambda t: np.array([1.0, 0.0, 0.0]))
    out['static_1n'] = stats(r2['records'], 0.4, 1.1, 'fn_fixed_sign')
    # 3. 0.1 s +1 N pulse
    r3 = simulate('pulse_1n_0p1s', ext_fn=lambda t: np.array([1.0, 0.0, 0.0]) if 0.2 <= t < 0.3 else np.zeros(3))
    out['pulse_1n_0p1s'] = {
        'peak': stats(r3['records'], 0.2, 0.45, 'fn_fixed_sign'),
        'decay_0p3_0p5': stats(r3['records'], 0.3, 0.5, 'fn_fixed_sign'),
        'tail_0p8_1p1': stats(r3['records'], 0.8, 1.1, 'fn_fixed_sign'),
    }
    # 4. arm joint motion, no contact
    r4 = simulate('arm_joint_motion_no_contact',
                  arm_fn=lambda t: 0.25 * math.sin(2 * math.pi * 1.0 * t))
    out['arm_joint_motion_no_contact'] = stats(r4['records'], 0.3, 1.1, 'fn_fixed_sign')
    # 5. pitch + rotor step, no contact
    r5 = simulate('pitch_rotor_step_no_contact',
                  rotor_fn=lambda t: np.array([0.25, -0.25, -0.25, 0.25]) if 0.2 <= t < 0.35 else np.zeros(4))
    out['pitch_rotor_step_no_contact'] = stats(r5['records'], 0.5, 1.1, 'fn_fixed_sign')
    # sign comparison on static case
    out['legacy_stage3_estimator_on_static_1n'] = stats(r2['records'], 0.4, 1.1, 'fn_stage3_sign')
    out['sign_convention'] = {
        'wall_at_x_m': 0.30,
        'free_space': 'x < 0.30',
        'paper_outward_normal': [-1.0, 0.0, 0.0],
        'implemented_contact_force_normal': [1.0, 0.0, 0.0],
        'note': 'Wall reaction on robot is +x; Stage 3 used the outward normal (-x) in dot products, producing negative fn_hat and zero after max(0,.).'
    }
    out['pass_criteria'] = {
        'static_1n_mean_abs_error_lt_0.15_n': abs(out['static_1n']['mean'] - 1.0) < 0.15,
        'no_contact_mean_abs_lt_0.05_n': abs(out['no_contact_free_flight']['mean']) < 0.05,
        'sign_positive_on_static_1n': out['static_1n']['mean'] > 0.8,
        'arm_motion_mean_abs_lt_0.15_n': abs(out['arm_joint_motion_no_contact']['mean']) < 0.15,
    }
    out['all_pass'] = all(out['pass_criteria'].values())
    path = Path('/mnt/c/Users/Administrator/Documents/ChatGPT/青苗计划/FixedRotorArm/R2/R2_STAGE4_ESTIMATOR_UNIT_TESTS.json')
    path.write_text(json.dumps(out, indent=2), encoding='utf-8')
    print(json.dumps(out, indent=2))


if __name__ == '__main__':
    main()
