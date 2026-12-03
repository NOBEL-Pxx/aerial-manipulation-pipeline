import numpy as np
import mujoco
import stage3_common as c
import stage4_nmpc as s4

m, d = c.load(c.MODEL_STAGE3)
c.reset(m, d, z=1.0, arm_deg=-90.0)
mujoco.mj_forward(m, d)
M, b = s4.state_mats(m, d)
m13 = M[:6, 6]
m31 = M[6, :6]
m33 = M[6, 6]
S = M[:6, :6] - np.outer(m13, m31) / m33
print('eig S', np.linalg.eigvalsh(S))
print('cond', np.linalg.cond(S))
print('m33', m33)
