"""P3 controller comparison matrix (MuJoCo prototype only)."""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import fra_lib as f

SCENARIOS = ["hover_static", "slow_arm", "fast_arm", "ee_free", "contact_controlled", "contact_sustained"]
MODES = ["A", "B", "C", "D"]
OUT = Path(__file__).resolve().parents[1] / "reports"
OUT.mkdir(parents=True, exist_ok=True)

rows = []
for scenario in SCENARIOS:
    for mode in MODES:
        r = f.run_scenario(mode, scenario, 5.0)
        r["task_family"] = "contact" if scenario.startswith("contact") else "noncontact"
        rows.append(r)
        print(mode, scenario, "task", r["task_success"], "flight", r["flight_stable"],
              "term_flight", r["terminal_flight_stable"], "safe", r["safety_ok"],
              "sat", r["actuator_saturation"],
              "err", round(r["task_error"], 4), "maxpos", round(r["max_base_pos_error_m"], 4))

payload = {
    "contract": "P3 MuJoCo prototype comparison; A-D are controller prototypes, not PX4 native SITL.",
    "duration_s": 5.0,
    "dt_s": f.DT,
    "thresholds": {
        "pos_tol_m": f.POS_TOL,
        "axis_tol_deg": f.AXIS_TOL_DEG,
        "wall_clear_min_m": f.WALL_CLEAR_MIN,
        "base_y_max_m": f.BASE_Y_MAX,
        "thrust_max_N": f.THRUST_MAX,
        "tau_max_Nm": f.TAU_MAX,
        "qvel_max_rad_s": f.QVEL_MAX,
    },
    "rows": rows,
}
(OUT / "P3_MATRIX.json").write_text(json.dumps(payload, indent=2, ensure_ascii=False), encoding="utf-8")
print("wrote", OUT / "P3_MATRIX.json")
