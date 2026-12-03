import math
import numpy as np, mujoco, stage3_common as c
m,d=c.load(c.MODEL_STAGE3); c.reset(m,d,z=1.0,arm_deg=-90.0)
fh,_,_=c.hover_forces(m,d); aids=c.rotor_ids(m)
for i,a in enumerate(aids):
    d.ctrl[a]=fh[i]
    if m.actuator_actadr[a]>=0: d.act[m.actuator_actadr[a]]=fh[i]
d.ctrl[m.actuator('arm_motor').id]=0.0
mujoco.mj_forward(m,d)
print('hover forces',fh,'actual',[d.actuator_force[a] for a in aids],'sum',sum(d.actuator_force[a] for a in aids))
print('qacc',d.qacc,'z',d.qpos[2])
for k in range(20):
    for i,a in enumerate(aids): d.ctrl[a]=fh[i]
    for _ in range(20): mujoco.mj_step(m,d)
    if k in (0,1,4,9,19): print(k, 'z',d.qpos[2], 'f', [round(float(d.actuator_force[a]),4) for a in aids], 'sum',round(sum(d.actuator_force[a] for a in aids),4), 'qaccz',round(float(d.qacc[2]),4))
