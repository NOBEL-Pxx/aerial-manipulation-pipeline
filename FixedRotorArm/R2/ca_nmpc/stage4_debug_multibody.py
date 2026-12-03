import math
import numpy as np
import mujoco
import stage3_common as c
import stage3_nmpc as n
import stage4_nmpc as s4

model, data = c.load(c.MODEL_STAGE3)
c.reset(model, data, z=1.0, arm_deg=-90.0)
data.qvel[:] = 0
data.qpos[7] = math.radians(-90)
mujoco.mj_forward(model, data)
M6, b6, m13 = s4.state_mats(model, data)
aids = c.rotor_ids(model)
f_act = np.array([data.actuator_force[a] for a in aids])
print('qpos', data.qpos)
print('qvel', data.qvel)
print('qacc', data.qacc)
print('f_act', f_act)
print('M6', M6)
print('b6', b6)
print('m13', m13)
print('hover', c.hover_forces(model, data))
x0 = n.qpos_to_state(data)
print('x0', x0)
print('M6 x0+b6', M6 @ np.concatenate((np.zeros(3), np.zeros(3))) + b6)
gen6 = np.concatenate((np.array([0, 0, np.sum(f_act)]), n.H_BODY4[1:4,:] @ f_act))
print('gen6', gen6)
print('acc6', np.linalg.solve(M6, gen6 - b6 - m13 * 0.0))
