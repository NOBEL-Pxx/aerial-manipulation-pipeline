import stage4_multibody_validate as m

for case in ['hover_fixed_arm', 'joint_step', 'base_pitch_arm', 'lateral_diff', 'initial_pitch']:
    r = m.simulate(case, 1)
    print(case, 'pos', r['pos_err_m'], 'att', r['att_err_deg'], 'eta', r['eta_err_rad'])
    print(' pred', r['x_pred'][:3], r['x_pred'][6:10], r['x_pred'][13:15])
    print(' mj  ', r['x_mujoco'][:3], r['x_mujoco'][6:10], r['x_mujoco'][13:15])
