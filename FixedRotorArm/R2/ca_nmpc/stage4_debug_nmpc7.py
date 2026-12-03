import numpy as np
import mujoco
import stage3_common as c
import stage3_nmpc as n
import stage4_nmpc as s4

model, data = c.load(c.MODEL_STAGE3)
c.reset(model, data, z=1.0, arm_deg=-90.0)
mujoco.mj_forward(model, data)
M7, b7 = s4.state_mats(model, data)
print('M7', M7)
print('eig', np.linalg.eigvalsh(M7))
print('b7', b7)
x0 = n.qpos_to_state(data)
print('x0', x0)
mpc = s4.NMPC4(use_ee=True)
r = mpc.solve(x0, np.array([0, 0, 1.0]), np.array([1, 0, 0, 0]), -np.pi/2, 0, 0, 0,
              np.zeros(4), M7, b7)
print(r['ok'], r['status'], r['solve_time'], r['iters'])
