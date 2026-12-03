import mujoco
import numpy as np

xml = """
<mujoco>
  <option gravity="0 0 0"/>
  <worldbody>
    <body name="b" pos="0 0 1">
      <freejoint/>
      <inertial pos="0.1 0 0" mass="1" diaginertia="0.1 0.1 0.1"/>
      <geom type="box" size="0.05 0.05 0.05"/>
    </body>
  </worldbody>
</mujoco>
"""
m = mujoco.MjModel.from_xml_string(xml)
d = mujoco.MjData(m)
mujoco.mj_forward(m, d)
d.qvel[4] = 1.0
mujoco.mj_forward(m, d)
print("xpos", d.xpos[1], "xipos", d.xipos[1], "cvel", d.cvel[1])
d.qvel[4] = 1.0
mujoco.mj_step(m, d)
print("after xipos", d.xipos[1], "cvel", d.cvel[1])
