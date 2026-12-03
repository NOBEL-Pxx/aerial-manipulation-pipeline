import mujoco
import numpy as np
import math

m = mujoco.MjModel.from_xml_path("model/underactuated_arm_freebase_joint.xml")
d = mujoco.MjData(m)
mujoco.mj_resetData(m, d)
d.qpos[:] = 0
d.qpos[0:3] = [0, 0, 1]
d.qpos[3:7] = [1, 0, 0, 0]
d.qpos[7] = 0
mujoco.mj_forward(m, d)
base_id = 1
print("com0", d.subtree_com[base_id])
P0 = np.zeros(3)
L0 = np.zeros(3)
for b in range(1, m.nbody):
    if m.body_mass[b] <= 0:
        continue
    r = np.array(d.xipos[b]) - np.array(d.subtree_com[base_id])
    v = np.array(d.cvel[b][3:6])
    w = np.array(d.cvel[b][0:3])
    R = np.array(d.xmat[b]).reshape(3, 3)
    I = R @ np.diag(m.body_inertia[b]) @ R.T
    P0 += m.body_mass[b] * v
    L0 += m.body_mass[b] * np.cross(r, v) + I @ w
print("P0 L0", P0, L0)

kp, kd, cmd, Ij = 400.0, 30.0, 0.02, 2.80125e-4
maxP = 0
maxL = 0
maxdrift = 0
com0 = np.array(d.subtree_com[base_id])
for k in range(1000):
    eta = d.qpos[7]
    eta_dot = d.qvel[6]
    tau = Ij * (kp * (cmd - eta) - kd * eta_dot)
    d.ctrl[0] = tau
    mujoco.mj_step(m, d)
    com = np.array(d.subtree_com[base_id])
    P = np.zeros(3)
    L = np.zeros(3)
    for b in range(1, m.nbody):
        if m.body_mass[b] <= 0:
            continue
        r = np.array(d.xipos[b]) - com
        v = np.array(d.cvel[b][3:6])
        w = np.array(d.cvel[b][0:3])
        R = np.array(d.xmat[b]).reshape(3, 3)
        I = R @ np.diag(m.body_inertia[b]) @ R.T
        P += m.body_mass[b] * v
        L += m.body_mass[b] * np.cross(r, v) + I @ w
    maxP = max(maxP, np.linalg.norm(P))
    maxL = max(maxL, np.linalg.norm(L))
    maxdrift = max(maxdrift, np.linalg.norm(com - com0))
print("final com", d.subtree_com[base_id])
print("final qpos", d.qpos)
print("maxP", maxP, "maxL", maxL, "maxdrift vs self", maxdrift)
print("final P L", P, L)
