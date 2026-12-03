import json, os
import numpy as np
import mujoco

MODEL = "/root/r2/ca/model/underactuated_arm.xml"
m = mujoco.MjModel.from_xml_path(MODEL)
d = mujoco.MjData(m)
mujoco.mj_resetData(m, d)
mujoco.mj_forward(m, d)

base_id = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "base")
arm_id = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "arm")
ee_id = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "ee")

mass_total = float(m.body_subtreemass[base_id])
com = np.asarray(d.subtree_com[base_id]).copy()
arm_com_local = np.array([0.05 + 0.1025, 0.0, 0.0])
analytic_com = (0.808 * np.array([0.0, 0.0, 0.0]) + 0.02 * arm_com_local) / (0.808 + 0.02)
# base origin at z=1 in the model; subtract it for body-frame comparison
base_pos = np.asarray(d.qpos[:3]).copy()

# free fall: zero velocity, no actuation
mujoco.mj_resetData(m, d)
d.qpos[2] = 1.0
mujoco.mj_forward(m, d)
for _ in range(100):
    mujoco.mj_step(m, d)
free_fall_z = float(d.qpos[2])
free_fall_vz = float(d.qvel[2])
# analytic z after 0.1 s: 1 - 0.5*9.81*0.1^2
analytic_z = 1.0 - 0.5 * 9.81 * 0.1 ** 2
analytic_vz = -9.81 * 0.1

out = {
    "model": MODEL,
    "nbody": int(m.nbody),
    "njnt": int(m.njnt),
    "nq": int(m.nq),
    "nv": int(m.nv),
    "total_mass_kg": mass_total,
    "base_body_mass_kg": float(m.body_mass[base_id]),
    "arm_body_mass_kg": float(m.body_mass[arm_id]),
    "subtree_com_world": com.tolist(),
    "base_position_world": base_pos.tolist(),
    "subtree_com_body_frame": (com - base_pos).tolist(),
    "analytic_com_body_frame": analytic_com.tolist(),
    "com_error_m": float(np.linalg.norm((com - base_pos) - analytic_com)),
    "ee_site_id": int(ee_id),
    "arm_joint_range_deg": m.jnt_range[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "arm_joint")].tolist(),
    "free_fall_z_after_0p1s": free_fall_z,
    "free_fall_vz_after_0p1s": free_fall_vz,
    "analytic_z_after_0p1s": analytic_z,
    "analytic_vz_after_0p1s": analytic_vz,
    "free_fall_z_error_m": free_fall_z - analytic_z,
    "free_fall_vz_error_m_per_s": free_fall_vz - analytic_vz,
    "all_finite": bool(np.all(np.isfinite(d.qpos)) and np.all(np.isfinite(d.qvel))),
}
print(json.dumps(out, indent=2))
os.makedirs("/root/r2/ca/reports", exist_ok=True)
with open("/root/r2/ca/reports/G0_model_validation.json", "w", encoding="utf-8") as f:
    json.dump(out, f, indent=2)
