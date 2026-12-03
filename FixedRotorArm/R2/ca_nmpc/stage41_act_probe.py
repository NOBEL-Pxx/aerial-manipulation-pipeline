import numpy as np, mujoco, stage3_common as c
m,d=c.load(c.MODEL_STAGE3); c.reset(m,d,z=1.0,arm_deg=-90.0)
a=m.actuator('rotor_act_1').id
adr=int(m.actuator_actadr[a])
for x in (0.0,4.0):
    d.act[adr]=x; d.ctrl[a]=4.0
    mujoco.mj_forward(m,d)
    print('initial act',x,'force',d.actuator_force[a])
    for k in range(100):
        d.ctrl[a]=4.0
        mujoco.mj_step(m,d)
        if k in (0,9,24,49,99): print(' t',(k+1)*m.opt.timestep,'act',d.act[adr],'force',d.actuator_force[a])
