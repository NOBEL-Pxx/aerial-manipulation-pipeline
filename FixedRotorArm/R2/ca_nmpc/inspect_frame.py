import numpy as np, mujoco, math
import stage3_common as c, stage3_nmpc as n
import stage42_audit as a
m,d,aids,fh,adr=a.model_setup(c.ROOT/'model'/'underactuated_arm_stage4_nowall.xml')
bid=m.body('base').id
print('initial qpos',d.qpos[:3],'xpos',d.xpos[bid],'com',d.subtree_com[bid],'ipos',m.body_ipos[bid])
for i,aa in enumerate(aids): d.ctrl[aa]=fh[i]
for k in range(50):
    tau,_,_,_=a.inverse_arm_tau(m,d,math.radians(-90),np.array([d.actuator_force[aa] for aa in aids]))
    d.ctrl[m.actuator('arm_motor').id]=tau
    mujoco.mj_step(m,d)
print('final qpos',d.qpos[:3],'xpos',d.xpos[bid],'com',d.subtree_com[bid])
print('qvel',d.qvel[:3],'qacc',d.qacc[:3])
print('subtree_linvel',d.subtree_linvel[bid])
