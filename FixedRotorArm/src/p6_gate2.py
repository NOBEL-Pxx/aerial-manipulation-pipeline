"""P6 Gate 2: control and contact benchmark credibility.

No controller architecture is added.  The existing A-D controllers are
re-run after two repairs: (1) bounded arm feedforward and disturbance
observer in B/C, (2) calibrated common outer-loop gains.  A low-speed
contact approach is added as a benchmark scenario, not as a new controller.
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

import fra_lib as f

OUT = Path(__file__).resolve().parents[1] / "reports"
SCENARIOS = [
    "hover_static", "hover_folded", "slow_arm", "fast_arm",
    "ee_free", "contact_controlled", "contact_sustained", "contact_safe",
]
MODES = ["A", "B", "C", "D"]


def main() -> None:
    rows = []
    for scenario in SCENARIOS:
        for mode in MODES:
            duration = 4.5 if scenario == "contact_safe" else 3.0 if scenario == "hover_folded" else 5.0
            r = f.run_scenario(mode, scenario, duration)
            r["task_family"] = "contact" if scenario.startswith("contact") else "noncontact"
            rows.append(r)
            print(mode, scenario, "task", r["task_success"], "flight", r["flight_stable"],
                  "safe", r["safety_ok"], "sat", r["actuator_saturation"],
                  "maxpos", round(r["max_base_pos_error_m"], 3), "F", round(r["max_contact_force_N"], 1))

    # Explicit anomaly and positive-example criteria.
    fast = {(r["mode"], r["scenario"]): r for r in rows}
    b_fast = fast[("B", "fast_arm")]
    c_fast = fast[("C", "fast_arm")]
    safe_contacts = [r for r in rows if r["scenario"] == "contact_safe" and r["contact_safe_positive"]]
    full_stable = [r for r in rows if r["task_family"] == "noncontact" and r["flight_stable"] and not r["actuator_saturation"]]
    full_stable_with_task = [r for r in rows if r["task_family"] == "noncontact" and r["flight_stable"] and r["task_success"] and not r["actuator_saturation"]]

    gate = {
        "gate": "G2_CONTROL_AND_CONTACT_BENCHMARK",
        "contract": "MuJoCo prototype only; not PX4 native SITL. No new controller was introduced.",
        "model_sha256": f.load_model() and __import__("hashlib").sha256(f.XML.read_text(encoding="utf-8").encode("utf-8")).hexdigest(),
        "duration_s_by_scenario": {s: (4.5 if s == "contact_safe" else 3.0 if s == "hover_folded" else 5.0) for s in SCENARIOS},
        "rows": rows,
        "repairs": {
            "outer_loop_kp_pos": f.FRAController("A", f.load_model()).kp_pos.tolist(),
            "outer_loop_kd_pos": f.FRAController("A", f.load_model()).kd_pos.tolist(),
            "arm_feedforward_limit_N": f.ARM_FF_MAX_N,
            "disturbance_force_limit_N": f.DIST_F_MAX_N,
            "contact_force_safe_limit_N": f.CONTACT_FORCE_SAFE_MAX,
        },
        "checks": {
            "b_fast_max_base_pos_m": float(b_fast["max_base_pos_error_m"]),
            "c_fast_max_base_pos_m": float(c_fast["max_base_pos_error_m"]),
            "b_c_fast_anomaly_fixed": bool(b_fast["max_base_pos_error_m"] < 0.2 and c_fast["max_base_pos_error_m"] < 0.2),
            "safe_contact_positive_count": len(safe_contacts),
            "safe_contact_modes": [r["mode"] for r in safe_contacts],
            "full_stable_noncontact_count": len(full_stable),
            "full_stable_noncontact_with_task_count": len(full_stable_with_task),
            "full_stable_modes_scenarios": [f"{r['mode']}:{r['scenario']}" for r in full_stable],
        },
    }
    # Gate passes only if B/C no longer diverge, a safe contact positive exists,
    # and at least one no-contact case has both full-process stability and task success.
    gate["pass"] = bool(
        gate["checks"]["b_c_fast_anomaly_fixed"]
        and gate["checks"]["safe_contact_positive_count"] >= 1
        and gate["checks"]["full_stable_noncontact_with_task_count"] >= 1
    )
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "P6_GATE2_CONTROL.json").write_text(json.dumps(gate, indent=2, ensure_ascii=False), encoding="utf-8")
    print(json.dumps({"pass": gate["pass"], "checks": gate["checks"]}, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
