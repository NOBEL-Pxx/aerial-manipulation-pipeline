"""P12 probe: inspect MuJoCo contact-frame force convention and attitude definitions."""
from __future__ import annotations
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

import numpy as np
import mujoco
import fra_lib as fl
import p11_core as p11

model = fl.load_model_contact("nominal")
d = fl.initial_data(model)
print("body masses", {mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, i): float(model.body_mass[i]) for i in range(model.nbody)})
print("wall friction", model.geom_friction[model.geom("wall_geom").id].tolist())

p = np.array([0.0, 0.0500, 1.6])
R = np.array([[1,0,0],[0,np.cos(np.deg2rad(-15)),-np.sin(np.deg2rad(-15))],[0,np.sin(np.deg2rad(-15)),np.cos(np.deg2rad(-15))]], float)
# direct placement of arm toward wall, no dynamics
d.qpos[:3] = p
d.qpos[3:7] = fl.quat_of_R(R)
d.qpos[7:10] = fl.q_from_ee_target(p, R, np.array([0.0, 0.4255, 1.52]))
d.qvel[:] = 0.0
mujoco.mj_forward(model, d)
print("ncon", d.ncon)
for i in range(d.ncon):
    c = d.contact[i]
    f6 = np.zeros(6)
    mujoco.mj_contactForce(model, d, i, f6)
    print("contact", i, "geoms", c.geom1, c.geom2, "dist", c.dist, "pos", c.pos.tolist())
    print("frame", c.frame.reshape(3,3))
    print("f6", f6)
    print("frame@f", (c.frame.reshape(3,3) @ f6[:3]).tolist())

R = fl.R_of(d)
print("att rot", np.degrees(np.arccos(np.clip((np.trace(R)-1)/2, -1, 1))))
print("tilt z", np.degrees(np.arccos(np.clip(R[2,2], -1, 1))))
print("R", R)
print("ee", fl.arm_fk(np.array(d.qpos[:3]), R, np.array(d.qpos[7:10]))["ee"])
print("ncon", d.ncon)
