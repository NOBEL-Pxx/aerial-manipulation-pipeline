import numpy as np
import mujoco
import casadi as ca
import stage3_common as c
import stage3_nmpc as n
import stage4_nmpc as s4

model, data = c.load(c.MODEL_STAGE3)
c.reset(model, data, z=1.0, arm_deg=-90.0)
mujoco.mj_forward(model, data)
M7, b7 = s4.state_mats(model, data)
x0 = n.qpos_to_state(data)
mpc = s4.NMPC4(use_ee=True)
# patch solver options after construction
opts = {'ipopt': {'max_iter': 100, 'print_level': 5, 'tol': 1e-3,
                  'acceptable_tol': 1e-2, 'warm_start_init_point': 'yes',
                  'bound_relax_factor': 1e-6},
        'print_time': True}
mpc.opti.solver('ipopt', opts)
try:
    r = mpc.solve(x0, np.array([0, 0, 1.0]), np.array([1, 0, 0, 0]), -np.pi/2, 0, 0, 0,
                  np.zeros(4), M7, b7)
    print(r['ok'], r['status'], r['iters'])
except Exception as e:
    print(type(e), e)
