import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
import numpy as np
import p12_core as p12
import p11_4_task_g_v2 as v2

s = p12.simulate(
    "A", "contact_safe", duration=v2.DEADLINE_S, approach_speed=0.052,
    contact_variant="nominal", dt_phys=0.0025, collect_log=True,
    retreat_start_s=v2.RETREAT_START_S, retreat_distance_m=v2.RETREAT_DISTANCE_M,
    retreat_ramp_s=v2.RETREAT_RAMP_S, base_retreat_distance_m=0.0,
    force_des_N=10.0, force_penetration_max_m=0.20,
    force_kp_m_per_N=2e-4, force_ki_m_per_N_s=5e-5,
    force_anti_windup=True, retreat_mode="force_exit", force_exit_ramp_s=0.20,
    arm_base_mode="actual",
)
print("summary", {k: s[k] for k in ("max_contact_force_N", "max_base_attitude_deg", "max_joint_velocity_rad_s")})
log = s["_log"]
print("n", len(log), "row0", log[0].keys())
for r in log:
    if r["ncon"] > 0:
        print("first contact", r["t"], r["contact_rows"], r["sum_normal_force_N"], r["sum_tangent_force_N"],
              r["base_att_deg"], r["thrust_tilt_deg"], r["ee"], r["contact_points_m"])
        break
mask = [r for r in log if 3.2 <= r["t"] <= 3.6]
print("hold n", len(mask))
print("att diff max", max(abs(r["base_att_deg"]-r["thrust_tilt_deg"]) for r in log))
print("hold force", np.mean([r["sum_normal_force_N"] for r in mask]), np.min([r["sum_normal_force_N"] for r in mask]), np.max([r["sum_normal_force_N"] for r in mask]))
print("hold att", max(r["base_att_deg"] for r in log), max(r["thrust_tilt_deg"] for r in log))
print("contact points", mask[len(mask)//2]["contact_points_m"])
