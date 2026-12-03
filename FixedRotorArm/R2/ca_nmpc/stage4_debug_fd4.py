import numpy as np
import stage4_multibody_validate as m
import stage4_nmpc as s4
import stage3_nmpc as n
import stage3_common as c
import mujoco

model, data, u, eta_cmd, f_eff, aids = m.prepare('hover_fixed_arm')
M6, b6, m13 = s4.state_mats(model, data)
x0 = n.qpos_to_state(data)
print('x0', x0, type(x0))
print('M6', M6[0,0], 'b6', b6)
print('FD4', m.FD4(x0, np.array([*u, np.radians(eta_cmd)]), f_eff, M6, b6, m13, 0., 0., 0.))
