import sys, numpy as np, mujoco
sys.path.insert(0,'/root/r2/pac')
from pac_standalone import FiberthexWallScene, HexarotorConfig
m=FiberthexWallScene
m.body_mass[1]=2.8
m.body_inertia[1]=np.array([0.115,0.114,0.194])
d=mujoco.MjData(m)
mujoco.mj_setConst(m,d)
mujoco.mj_resetData(m,d)
d.qpos[2]=1.0
robot=HexarotorConfig(mass=2.8,arm_length=0.35,alpha_tilt=20.0,Jxx=.115,Jyy=.114,Jzz=.194,c_f=11.75e-4,c_t=2.388e-5,w_min=16,w_max=110)
from utils.utils import alloc
GF,GT=alloc(6,0.35,20.0,0.0,11.75e-4,2.388e-5)
G=np.vstack([GF,GT])
hover=robot.get_hover_force()
w=G@(np.ones(6)*hover)
print('hover force',hover,'wrench',w)
for i,k in enumerate(['Force_X','Force_Y','Force_Z','Torque_X','Torque_Y','Torque_Z']):
    a=mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_ACTUATOR,k); d.ctrl[a]=w[i]
for i in range(1000):
    mujoco.mj_step(m,d)
print('t',d.time,'qpos',d.qpos[:3],'qvel',d.qvel[:3])
