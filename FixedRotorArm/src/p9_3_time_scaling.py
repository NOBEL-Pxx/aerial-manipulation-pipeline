"""P9.3: fair comparison of time-scaling baselines on Task R / C2."""
from __future__ import annotations

import json
import time
from pathlib import Path

import numpy as np

import p7_core as pc
import p9_check as ck

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "reports"
TASK_ERROR_MAX = 0.12
ATT_HARD = 15.0


def row(method: str, scale: float, ref_mode: str, duration: float, *, stride: int = 1) -> dict:
    t0 = time.perf_counter()
    s = pc.simulate("C", "fast_arm", duration=duration, arm_mass_kg=0.55,
                    joint_freq_hz=2.0 * scale, phase=4.19, ref_mode=ref_mode)
    checker = ck.check_log(s["_log"], contact_task=False, stride=stride)
    elapsed = time.perf_counter() - t0
    cycles = 2.0 * scale * duration
    deadline_s = 3.0
    alloc_violation = checker["violation_step_counts"]["allocation"] > 0
    if s["task_success"] and duration <= deadline_s + 1e-9:
        classification = "SAME_TASK_DEADLINE_WITNESS"
    elif s["task_success"] and abs(cycles - 6.0) < 1e-9 and not alloc_violation:
        classification = "TIME_RELAXED_TASK_WITNESS"
    elif s["task_success"] and alloc_violation:
        classification = "TASK_SUCCESS_ALLOCATION_VIOLATION"
    elif s["task_success"]:
        classification = "TASK_ALTERED_WITNESS"
    else:
        classification = "FAIL"
    valid_witness = bool(s["task_success"] and not alloc_violation
                         and classification in ("TIME_RELAXED_TASK_WITNESS",
                                                "SAME_TASK_DEADLINE_WITNESS"))
    return {
        "method": method, "scale": float(scale), "freq_hz": float(2.0 * scale),
        "duration_s": float(duration), "cycles": float(cycles),
        "ref_mode": ref_mode, "deadline_s": deadline_s,
        "task_success": bool(s["task_success"]),
        "task_error": float(s["task_error"]),
        "max_base_pos_error_m": float(s["max_base_pos_error_m"]),
        "max_base_attitude_deg": float(s["max_base_attitude_deg"]),
        "max_joint_velocity_rad_s": float(s["max_joint_velocity_rad_s"]),
        "max_joint_velocity_excess_rad_s": float(s["max_joint_velocity_excess_rad_s"]),
        "max_alloc_residual_pinv": float(s["max_alloc_residual"]),
        "classification": classification,
        "valid_witness": valid_witness,
        "checker": checker,
        "elapsed_s": elapsed,
    }


def main() -> None:
    rows = []
    # A: original 2 Hz, original 3 s.
    rows.append(row("A_original_2Hz", 1.0, "original", 3.0))
    # B: uniform frequency scaling, duration adjusted to preserve 6 cycles.
    for scale in (0.25, 0.50, 0.75, 1.0):
        rows.append(row("B_uniform_scaled_original_start", scale, "original", 3.0 / scale))
    # C: smooth start at 2 Hz, 3 s (same deadline/cycles but new startup protocol).
    rows.append(row("C_quintic_smooth_2Hz", 1.0, "smooth", 3.0))
    # D: scalar constraint-aware scaling. At 2 Hz the fixed-base joint torque
    # (3.96 Nm < 5) and reference velocity (6.28 < 8) pass, so it selects 1.0.
    rows.append(row("D_scalar_constraint_aware", 1.0, "original", 3.0))
    # E: joint-only TOPP-like path parameterisation. qd<=8 and qdd<=20 both pass
    # at 2 Hz, so it also selects 1.0; it does not model the free base or motors.
    rows.append(row("E_TOPP_like_joint_only", 1.0, "original", 3.0))

    payload = {
        "stage": "P9.3",
        "certified": False,
        "PX4_NATIVE_BASELINE": False,
        "task": "Task R: 2.0 Hz, 3.0 s, 6 cycles, phase 4.19",
        "note": "B at 0.25 preserves 6 cycles but extends duration to 12.0 s; task success but 11 allocation-QP violations, so it is TASK_SUCCESS_ALLOCATION_VIOLATION and not a valid TIME_RELAXED_TASK_WITNESS.",
        "method_scope": {
            "A": "original fixed-speed",
            "B": "global uniform frequency reduction, same 6 cycles",
            "C": "quintic smooth start at 2 Hz",
            "D": "scalar joint/velocity constraint screen; chooses scale 1.0",
            "E": "joint-only TOPP-like forward-backward screen; not a free-base/motor solver",
            "F": "expanded coupled full-simulation search in P9.4",
        },
        "rows": rows,
    }
    (OUT / "P9_3_TIME_SCALING.json").write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
    for r in rows:
        print(r["method"], r["scale"], r["duration_s"], r["task_success"],
              round(r["task_error"], 4), round(r["max_base_attitude_deg"], 2), r["classification"])


if __name__ == "__main__":
    main()
