import mujoco
import numpy as np

XML = """
<mujoco model="rotor_actuator_probe">
  <compiler angle="degree" inertiafromgeom="false"/>
  <option gravity="0 0 0" timestep="0.001"/>
  <worldbody>
    <body name="base" pos="0 0 1">
      <freejoint/>
      <inertial pos="0 0 0" mass="1" diaginertia="0.1 0.1 0.1"/>
      <geom type="box" size="0.1 0.1 0.1"/>
      <site name="r1" pos="0.2 0 0" size="0.01"/>
    </body>
  </worldbody>
  <actuator>
    <general name="a1" site="r1" gear="0 0 1 0 0 0" dyntype="filter" dynprm="0.05" ctrlrange="0 5" forcerange="0 5"/>
  </actuator>
</mujoco>
"""
m = mujoco.MjModel.from_xml_string(XML)
d = mujoco.MjData(m)
mujoco.mj_forward(m, d)
print("nu", m.nu, "nq", m.nq, "nv", m.nv)
print("actuator_force", d.actuator_force)
print("qfrc_actuator", d.qfrc_actuator)
d.ctrl[0] = 1.0
for k in range(100):
    mujoco.mj_step(m, d)
print("after 0.1s: act_force", d.actuator_force, "act", d.act)
print("qacc", d.qacc)
print("qvel", d.qvel)
print("qpos", d.qpos)
