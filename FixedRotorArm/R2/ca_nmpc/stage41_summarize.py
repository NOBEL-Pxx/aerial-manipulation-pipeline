import json
A=json.load(open('/mnt/c/Users/Administrator/Documents/ChatGPT/青苗计划/FixedRotorArm/R2/R2_STAGE41_CONSISTENCY_AUDIT.json'))
print('P0')
for r in A['P0_arm_gain']:
    print(r['eta_deg'], 'qacc_torque', r['qacc_with_torque_gain_rad_s2'], 'qacc_desired', r['qacc_with_desired_acc_torque_rad_s2'], 'desired', r['interpretation_A_desired_acc_rad_s2'])
print('P1')
for side in ('stage3','stage4'):
    z=A['P1_single_solve'][side]
    print(side, 'u0', z['u0'], 'a0', z['a0'], 'pred_y', z['pred_y_gain'])
print('P2')
for r in A['P2_continuous']:
    print(r['case'], 'm7base', r['err_m7_base_norm'], 'm7ang', r['err_m7_ang_norm'], 'm7joint', r['err_m7_joint'], 'm6base', r['err_m6_base_norm'], 'm6ang', r['err_m6_ang_norm'], 'qacc', r['qacc_mujoco'][:3])
print('P3')
for r in A['P3_fair_prediction']:
    print(r['mode'], r['steps'], 'm6pos', r['m6_pos_err_m'], 'm6att', r['m6_att_err_deg'], 'm7pos', r['m7_pos_err_m'], 'm7att', r['m7_att_err_deg'], 'mjz', r['mujoco_final_p'][2])
