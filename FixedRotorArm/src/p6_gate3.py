"""P6 Gate 3: repeatable scientific-phenomenon scan on the frozen MuJoCo model.

This is a benchmark scan, not a new controller.  It varies arm mass, joint
frequency, phase, approach speed, and wall-contact parameters.  Conditions are
paired across A-D, repeated over three phases, and a small holdout set is
evaluated with the same predicates.
"""
from __future__ import annotations

import hashlib
import json
from pathlib import Path

import numpy as np

import fra_lib as f

OUT = Path(__file__).resolve().parents[1] / "reports"
MODES = ["A", "B", "C", "D"]
MASSES = [0.30, 0.55, 0.80]
FREQS = [0.5, 2.0, 3.0]
PHASES = [0.0, 2.0 * np.pi / 3.0, 4.0 * np.pi / 3.0]


def compact(mode: str, scenario: str, mass: float, freq: float, phase: float,
            speed: float | None, variant: str, duration: float, r: dict) -> dict:
    return {
        "mode": mode, "scenario": scenario,
        "arm_mass_kg": mass, "joint_freq_hz": freq, "phase_rad": phase,
        "approach_speed_m_s": speed, "contact_variant": variant,
        "duration_s": duration,
        "task_success": r["task_success"], "task_error": r["task_error"],
        "flight_stable": r["flight_stable"], "safety_ok": r["safety_ok"],
        "actuator_saturation": r["actuator_saturation"],
        "max_base_pos_error_m": r["max_base_pos_error_m"],
        "max_base_attitude_deg": r["max_base_attitude_deg"],
        "max_joint_velocity_rad_s": r["max_joint_velocity_rad_s"],
        "max_contact_force_N": r["max_contact_force_N"],
        "min_wall_clearance_m": r["min_wall_clearance_m"],
        "contact_steps": r["contact_steps"],
        "contact_safe_positive": r["contact_safe_positive"],
    }


def main() -> None:
    config_hash = hashlib.sha256(f.XML.read_text(encoding="utf-8").encode("utf-8")).hexdigest()
    stability_rows = []
    for mass in MASSES:
        for freq in FREQS:
            for phase in PHASES:
                for mode in MODES:
                    r = f.run_scenario(mode, "fast_arm", 3.0,
                                       arm_mass_scale=mass / 0.55, phase=phase,
                                       joint_freq=freq, contact_variant="nominal")
                    stability_rows.append(compact(mode, "fast_arm", mass, freq, phase,
                                                  None, "nominal", 3.0, r))
                    print("stability", mode, mass, freq, round(phase, 2),
                          "task", r["task_success"], "safe", r["safety_ok"],
                          "maxp", round(r["max_base_pos_error_m"], 3))

    contact_rows = []
    speeds = [0.02, 0.05, 0.10]
    variants = ["soft", "nominal", "stiff"]
    for speed in speeds:
        duration = max(2.5, 0.1555 / speed + 1.5)
        for variant in variants:
            for phase in PHASES:
                for mode in MODES:
                    r = f.run_scenario(mode, "contact_safe", duration,
                                       phase=phase, approach_speed=speed,
                                       contact_variant=variant)
                    contact_rows.append(compact(mode, "contact_safe", 0.55, 0.0, phase,
                                                speed, variant, duration, r))
                    print("contact", mode, speed, variant, round(phase, 2),
                          "task", r["task_success"], "safe", r["safety_ok"],
                          "pos", r["contact_safe_positive"], "F", round(r["max_contact_force_N"], 1),
                          "wall", round(r["min_wall_clearance_m"], 4))

    # Holdout: one mass/frequency and one contact condition not on the main grid.
    holdout = []
    for mode in MODES:
        r = f.run_scenario(mode, "fast_arm", 3.0, arm_mass_scale=0.65 / 0.55,
                           phase=0.7, joint_freq=2.5, contact_variant="nominal")
        holdout.append(compact(mode, "fast_arm", 0.65, 2.5, 0.7, None, "nominal", 3.0, r))
    for mode in MODES:
        r = f.run_scenario(mode, "contact_safe", 4.4, phase=0.7,
                           approach_speed=0.075, contact_variant="stiff")
        holdout.append(compact(mode, "contact_safe", 0.55, 0.0, 0.7, 0.075, "stiff", 4.4, r))

    def counts(rows, key):
        total = len(rows)
        return {
            "n": total,
            "task_fail": sum(not r["task_success"] for r in rows),
            "safe_fail": sum(not r["safety_ok"] for r in rows),
            "numeric_drift_gt_0.5m": sum(r["max_base_pos_error_m"] > 0.5 for r in rows),
            "saturation": sum(r["actuator_saturation"] for r in rows),
        }

    # Per-condition A failure interval summary; this is descriptive, not a physics proof.
    conditions = []
    for mass in MASSES:
        for freq in FREQS:
            rows = [r for r in stability_rows if r["mode"] == "A" and r["arm_mass_kg"] == mass and r["joint_freq_hz"] == freq]
            conditions.append({
                "arm_mass_kg": mass, "joint_freq_hz": freq,
                "n": len(rows),
                "task_fail": sum(not r["task_success"] for r in rows),
                "safe_fail": sum(not r["safety_ok"] for r in rows),
                "numeric_drift_gt_0.5m": sum(r["max_base_pos_error_m"] > 0.5 for r in rows),
                "max_base_pos_error_m": max(r["max_base_pos_error_m"] for r in rows),
            })

    gate = {
        "gate": "G3_REPEATABLE_PHENOMENON",
        "contract": "Frozen MuJoCo model; no new controller; no PX4 native result.",
        "model_sha256": config_hash,
        "stability_counts": counts(stability_rows, None),
        "contact_counts": counts(contact_rows, None),
        "holdout_counts": counts(holdout, None),
        "stability_rows": stability_rows,
        "contact_rows": contact_rows,
        "holdout_rows": holdout,
        "a_condition_summary": conditions,
        "notes": [
            "three phases are deterministic initial-phase repeats, not random-seed Monte Carlo",
            "failure here means task/safety predicate failure in this prototype; it is not a physical-infeasibility proof",
            "the holdout set is evaluated after the thresholds, not used to calibrate them",
        ],
    }
    three_hz = [r for r in stability_rows if r["joint_freq_hz"] == 3.0]
    holdout_fast = [r for r in holdout if r["scenario"] == "fast_arm"]
    gate["reproducible_failure"] = bool(
        len(three_hz) > 0 and all(not r["task_success"] for r in three_hz)
        and len(holdout_fast) > 0 and all(not r["task_success"] for r in holdout_fast)
    )
    gate["scientific_gap_confirmed"] = False
    gate["gap_reason"] = (
        "At 3 Hz A/B/C/D all fail; no mature baseline retains task success, "
        "so the failure cannot be attributed specifically to decoupled control. "
        "Many failures are numerical divergence/saturation, not physical evidence."
    )
    gate["new_algorithm_authorized"] = False
    gate["pass"] = False
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "P6_GATE3_SCAN.json").write_text(json.dumps(gate, indent=2, ensure_ascii=False), encoding="utf-8")
    print(json.dumps({"stability": gate["stability_counts"], "contact": gate["contact_counts"], "holdout": gate["holdout_counts"]}, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
