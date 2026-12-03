import mujoco, numpy as np, math
import stage3_common as c
m, d = c.load(c.MODEL_STAGE3)
c.reset(m, d, z=1.0, arm_deg=0.0)
# rotate body 90 deg about z: q=[cos45,0,0,sin45]
d.qpos[3:7] = [math.cos(math.pi/4), 0, 0, math.sin(math.pi/4)]
d.qvel[0:3] = [1.0, 0, 0]
d.qvel[3:6] = [0, 0, 0]
mujoco.mj_forward(m, d)
print('x before', d.qpos[0:3])
print('qacc', d.qacc[0:3], 'qvel', d.qvel[0:3])
for _ in range(10):
    mujoco.mj_step(m, d)
print('x after 10ms', d.qpos[0:3], 'qvel', d.qvel[0:3])
# now body y 90 deg: q=[cos45,0,sin45,0], qvel x=1
c.reset(m, d, z=1.0, arm_deg=0.0)
d.qpos[3:7] = [math.cos(math.pi/4), 0, math.sin(math.pi/4), 0]
d.qvel[0:3] = [1.0, 0, 0]
mujoco.mj_forward(m, d)
print('yrot qacc world?', d.qacc[0:3])
for _ in range(10): mujoco.mj_step(m, d)
print('yrot x after', d.qpos[0:3])
