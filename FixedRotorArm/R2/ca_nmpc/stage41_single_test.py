import math
import numpy as np, mujoco, stage3_common as c, stage3_nmpc as n
import stage41_nmpc as s41
m,d=c.load(c.MODEL_STAGE3); c.reset(m,d,z=1.0,arm_deg=-90.0)
fh,_,_=c.hover_forces(m,d); aids=c.rotor_ids(m)
for i,a in enumerate(aids): d.ctrl[a]=fh[i]; d.act[m.actuator_actadr[a]]=fh[i]
mujoco.mj_forward(m,d)
x0=n.qpos_to_state(d); M6,b6,m13=s41.state_mats(m,d)
opt=s41.NMPC4(use_ee=True)
r=opt.solve(x0,np.array([0.0,0.05,1.0]),np.array([1,0,0,0]),math.radians(-90),0,0,0,fh,M6,b6,m13,None)
print('ok',r['ok'],r['status'],'u0',r['U'][:,0],'a0',r['a_mpc'],'alpha0',r['alpha_mpc'],'eta_dd',r['eta_ddot_mpc'])
print('sumf',r['U'][:4,0].sum(),'predp',r['X'][:,1])
