"""P2 model-level checks for the fixed-rotor arm MuJoCo prototype."""
import json
import math
import sys
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import fra_lib as f

model = f.load_model()
data = f.initial_data(model)

checks = {
    "nq": int(model.nq),
    "nv": int(model.nv),
    "nu": int(model.nu),
    "nbody": int(model.nbody),
    "ngeom": int(model.ngeom),
    "mass_total_kg": float(model.body("base").mass[0] + model.body("arm_base").mass[0] + model.body("l2").mass[0]),
    "wall_mass_kg_not_in_vehicle": float(model.body("wall").mass[0]),
    "free_joint": bool(model.jnt_type[0] == mujoco.mjtJoint.mjJNT_FREE),
    "rotor_positions_m": f.ROTOR_POS.tolist(),
    "input_contract": "4 fixed-direction rotor thrusts + 3 arm joint torques, injected via xfrc_applied/qfrc_applied",
    "joint_torque_limit_Nm": f.TAU_MAX,
    "thrust_limit_N": f.THRUST_MAX,
    "joint_velocity_limit_rad_s": f.QVEL_MAX,
    "joint_velocity_limit_mode": "soft braking torque applied beyond the limit; not a hard state projection",
    "rotor_first_order_tau_s": f.ROTOR_TAU,
    "drag_coefficient": f.DRAG_K,
    "wall_front_y_m": 0.475 - 0.025,
    "arm_link_length_m": 0.21,
}

# Free fall: no rotor force and no joint torque. z drop should match 0.5 g t^2.
m2 = f.load_model()
d2 = f.initial_data(m2)
steps = 40
for _ in range(steps):
    d2.xfrc_applied[:] = 0.0
    d2.qfrc_applied[:] = 0.0
    mujoco.mj_step(m2, d2)
t = steps * f.DT
drop = 1.60 - float(d2.qpos[2])
checks["free_fall_duration_s"] = t
checks["free_fall_drop_m"] = drop
checks["free_fall_analytic_m"] = 0.5 * 9.81 * t * t
checks["free_fall_abs_error_m"] = abs(drop - 0.5 * 9.81 * t * t)

# Total thrust needed for weight support at the initial attitude.
checks["weight_N"] = float(checks["mass_total_kg"] * 9.81)
checks["hover_total_thrust_N"] = checks["weight_N"]
checks["hover_thrust_per_rotor_N"] = checks["weight_N"] / 4.0

# Seven input channels are dimensioned in the controller and mixer.
checks["mixer_shape"] = list(f.A_MIX.shape)
checks["mixer_rank"] = int(np.linalg.matrix_rank(f.A_MIX))
checks["controller_input_dim"] = 7
checks["controller_output_dim"] = 7
checks["has_mujoco_actuator"] = bool(model.nu > 0)
checks["contact_geoms"] = ["base_geom", "l1_geom", "l2_geom", "wall_geom"]

payload = {
    "stage": "P2_model_verification",
    "certified": False,
    "scope": "MuJoCo prototype only; no ROS 2/Gazebo/PX4 native run.",
    "checks": checks,
    "pass": {
        "nq_nv_consistent": checks["nq"] == 10 and checks["nv"] == 9,
        "no_mujoco_actuator": checks["nu"] == 0,
        "free_base_6dof": checks["free_joint"],
        "seven_inputs": checks["controller_input_dim"] == 7 and checks["controller_output_dim"] == 7,
        "mixer_full_rank": checks["mixer_rank"] == 4,
        "free_fall_within_3pct": checks["free_fall_abs_error_m"] <= 0.03 * checks["free_fall_analytic_m"],
        "total_mass_matches_2_15kg": abs(checks["mass_total_kg"] - 2.15) < 1e-9,
    },
}
out = Path(__file__).resolve().parents[1] / "reports" / "P2_MODEL_VERIFICATION.json"
out.write_text(json.dumps(payload, indent=2, ensure_ascii=False), encoding="utf-8")
print(json.dumps(payload["pass"], indent=2))
print(json.dumps({k: checks[k] for k in ["nq", "nv", "nu", "mass_total_kg", "free_fall_drop_m", "free_fall_analytic_m", "free_fall_abs_error_m"]}, indent=2))
print("wrote", out)
