"""P9.5: four-stage contact task and position-force admittance baseline."""
from __future__ import annotations

import csv
import json
from pathlib import Path

import numpy as np

import fra_lib as fl
import p7_core as pc
import p9_check as ck

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "reports"
FMIN, FMAX, TWIN = 5.0, 30.0, 0.20
PHASES = {"approach": [0.0, 2.95], "establish": [2.95, 3.05],
          "hold": [3.05, 3.80], "retreat": [3.80, 4.20]}


def analyze(s: dict) -> dict:
    log = s["_log"]
    best = cur = 0
    best_start = best_end = None
    cur_start = None
    best_force_max = 0.0
    best_force_min = float("inf")
    cur_force_max = 0.0
    cur_force_min = float("inf")
    for row in log:
        ok = (5.0 <= row["sum_normal_force_N"] <= 30.0
              and row["l2_contact"] and not row["l1_contact"]
              and not row["base_contact"])
        f = float(row["sum_normal_force_N"])
        if ok:
            if cur == 0:
                cur_start = row["t"]
                cur_force_max = f
                cur_force_min = f
            cur += 1
            cur_force_max = max(cur_force_max, f)
            cur_force_min = min(cur_force_min, f)
            if cur > best:
                best = cur
                best_start, best_end = cur_start, row["t"]
                best_force_max = cur_force_max
                best_force_min = cur_force_min
        else:
            cur = 0
    checker = ck.check_log(log, contact_task=True, stride=1)
    return {
        "task_success": bool(s["task_success"]),
        "safety_ok": bool(s["safety_ok"]),
        "pos_error_final_m": float(s["pos_error_final_m"]),
        "pre_contact_ee_speed_m_s": float(s["pre_contact_ee_speed_m_s"]),
        "contact_duration_s": float(s["contact_duration_s"]),
        "contact_impulse_Ns": float(s["contact_impulse_Ns"]),
        "max_contact_force_N": float(s["max_contact_force_N"]),
        "max_penetration_m": float(s["max_penetration_m"]),
        "max_base_pos_error_m": float(s["max_base_pos_error_m"]),
        "max_base_attitude_deg": float(s["max_base_attitude_deg"]),
        "max_joint_velocity_rad_s": float(s["max_joint_velocity_rad_s"]),
        "joint_sat_fraction": float(s["joint_sat_fraction"]),
        "thrust_sat_fraction": float(s["thrust_sat_fraction"]),
        "max_alloc_residual_pinv": float(s["max_alloc_residual"]),
        "longest_sustained_s": best * fl.DT,
        "longest_sustained_start_s": best_start,
        "longest_sustained_end_s": best_end,
        "max_force_in_window_N": float(best_force_max),
        "min_force_in_window_N": float(best_force_min) if best > 0 else None,
        "sustained_contact_qualifies": bool(best * fl.DT >= TWIN - 1e-12
                                            and s["task_success"] and s["safety_ok"]),
        "checker": checker,
    }


def run(label: str, mode: str, *, force: bool, variant: str = "nominal",
        initial_offset=None) -> dict:
    kwargs = dict(duration=4.2, approach_speed=0.052, contact_variant=variant,
                  retreat_start_s=3.80, retreat_distance_m=0.02, retreat_ramp_s=0.4,
                  collect_log=True)
    if force:
        kwargs.update(force_des_N=10.0, force_penetration_max_m=0.10,
                      force_kp_m_per_N=5e-4, force_ki_m_per_N_s=2e-4)
    if initial_offset is not None:
        kwargs["initial_base_offset"] = initial_offset
    s = pc.simulate(mode, "contact_safe", **kwargs)
    r = analyze(s)
    r.update({"label": label, "mode": mode, "force_control": force,
              "contact_variant": variant,
              "initial_base_offset": initial_offset})
    return r


def main() -> None:
    rows = []
    for mode in "ABCD":
        rows.append(run(f"baseline_{mode}_no_force", mode, force=False))
    primary = run("admittance_A_nominal", "A", force=True)
    rows.append(primary)

    repeats = []
    for variant in ("soft", "nominal", "stiff"):
        for off in (0.0, -0.002, 0.002):
            repeats.append(run(f"repeat_{variant}_{off:+}", "A", force=True,
                               variant=variant, initial_offset=[0.0, off, 0.0]))

    trace = []
    # Re-run the primary to keep a force trace without storing the whole log.
    s = pc.simulate("A", "contact_safe", duration=4.2, approach_speed=0.052,
                    force_des_N=10.0, force_penetration_max_m=0.10,
                    force_kp_m_per_N=5e-4, force_ki_m_per_N_s=2e-4,
                    retreat_start_s=3.80, retreat_distance_m=0.02,
                    retreat_ramp_s=0.4, collect_log=True)
    for t in np.arange(2.80, 4.201, 0.05):
        row = s["_log"][min(len(s["_log"]) - 1, int(round(t / fl.DT)))]
        trace.append({"t": float(t), "force_N": float(row["sum_normal_force_N"]),
                      "penetration_m": float(row["max_penetration_m"]),
                      "l2_contact": bool(row["l2_contact"]),
                      "base_y_m": float(row["base_p"][1])})

    positive = sum(1 for r in repeats if r["sustained_contact_qualifies"])
    payload = {
        "stage": "P9.5",
        "certified": False,
        "PX4_NATIVE_BASELINE": False,
        "task": "Task G: 4.2 s, one approach-contact-hold-retreat operation",
        "phases_s": PHASES,
        "criterion": {"force_N": [FMIN, FMAX], "sustained_s": TWIN,
                      "operating_link": "l2", "l1/base no contact": True},
        "note": "The 0.10 m is an internal admittance target offset, not a relaxed force threshold; actual wall force remains <=30 N.",
        "baseline_rows": rows,
        "primary_witness": primary,
        "repeatability": {"n": len(repeats), "positive": positive,
                          "rows": repeats},
        "force_trace": trace,
        "interpretation": (
            "A position-force admittance baseline gives a sustained contact positive in the nominal model, "
            "but the stiff-contact variants exceed 30 N. No hardware calibration is claimed."
        ),
    }
    (OUT / "P9_5_CONTACT.json").write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
    with (OUT / "P9_5_FORCE_TRACE.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=["t", "force_N", "penetration_m", "l2_contact", "base_y_m"])
        w.writeheader()
        w.writerows(trace)
    print("primary", primary["sustained_contact_qualifies"], primary["longest_sustained_s"],
          primary["max_contact_force_N"], primary["max_base_attitude_deg"])
    print("repeats", positive, "/", len(repeats))


if __name__ == "__main__":
    main()
