"""P12.3: counterfactual attitude-cap diagnostic scan.

The controller is unchanged.  For each setpoint (5/8/10 N) we run the same
C_revision trajectory and then apply the attitude caps as an *observational*
admissibility filter.  This does not enforce a new controller constraint and
does not alter Task G-v2.  Any cap other than 15 deg is marked
COUNTERFACTUAL_RELAXATION.
"""
from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any

import numpy as np

import p12_core as p12

ROOT = Path(__file__).resolve().parents[1]
REPORTS = ROOT / "reports"
REPORTS.mkdir(parents=True, exist_ok=True)

HOLD = (3.20, 3.60)
CAPS = (10.0, 15.0, 20.0, 25.0, 30.0)
FORCES = (5.0, 8.0, 10.0)
M_TOTAL = 2.15
G = 9.81
MU = 0.50


def run_c(force_target: float) -> dict[str, Any]:
    return p12.simulate(
        "A", "contact_safe", duration=4.2, approach_speed=0.052,
        contact_variant="nominal", dt_phys=0.0025, collect_log=True,
        retreat_start_s=3.60, retreat_distance_m=0.03,
        retreat_ramp_s=0.50, base_retreat_distance_m=0.0,
        force_des_N=force_target, force_penetration_max_m=0.20,
        force_kp_m_per_N=2e-4, force_ki_m_per_N_s=5e-5,
        force_anti_windup=True, retreat_mode="force_exit",
        force_exit_ramp_s=0.20, arm_base_mode="actual",
    )


def cap_summary(rows: list[dict[str, Any]], cap: float, target: float) -> dict[str, Any]:
    att = np.array([r["base_att_deg"] for r in rows], float)
    tilt = np.array([r["thrust_tilt_deg"] for r in rows], float)
    force = np.array([r["sum_normal_force_N"] for r in rows], float)
    mask = np.maximum(att, tilt) <= cap + 1e-9
    n = int(mask.sum())
    if n == 0:
        return {
            "cap_deg": cap, "label": "FORMAL_15" if abs(cap - 15.0) < 1e-9 else "COUNTERFACTUAL_RELAXATION",
            "n_samples": 0, "fraction": 0.0, "force_mean_N": None,
            "force_min_N": None, "force_max_N": None, "force_mae_N": None,
            "force_rmse_N": None, "max_att_deg": None,
            "tracking_within_2N": None, "note": "no sample satisfies the cap",
        }
    f = force[mask]
    return {
        "cap_deg": cap, "label": "FORMAL_15" if abs(cap - 15.0) < 1e-9 else "COUNTERFACTUAL_RELAXATION",
        "n_samples": n, "fraction": float(n / len(rows)),
        "force_mean_N": float(np.mean(f)), "force_min_N": float(np.min(f)),
        "force_max_N": float(np.max(f)), "force_mae_N": float(np.mean(np.abs(f - target))),
        "force_rmse_N": float(np.sqrt(np.mean((f - target) ** 2))),
        "max_att_deg": float(np.max(att[mask])),
        "tracking_within_2N": bool(np.all(np.abs(f - target) <= 2.0)),
        "note": "observational filter; same controller and trajectory, cap not enforced",
    }


def static_bound(cap_deg: float) -> float:
    """Maximum static normal force with vertical Coulomb friction, if feasible."""
    t = math.radians(cap_deg)
    denom = 1.0 / math.tan(t) - MU
    if denom <= 0:
        return float("inf")
    return M_TOTAL * G / denom


def main() -> None:
    results = []
    csv_rows = []
    for target in FORCES:
        s = run_c(target)
        log = s["_log"]
        rows = [r for r in log if HOLD[0] <= r["t"] <= HOLD[1]]
        for cap in CAPS:
            rec = cap_summary(rows, cap, target)
            rec["force_target_N"] = target
            rec["static_bound_from_cap_N"] = static_bound(cap)
            rec["actual_full_hold_att_max_deg"] = float(max(r["base_att_deg"] for r in rows))
            results.append(rec)
            csv_rows.append(rec)
            print(target, cap, rec["n_samples"], rec["force_mean_N"], rec["tracking_within_2N"])

    payload = {
        "stage": "P12.3", "certified": False, "px4_native_baseline": False,
        "formal_cap_deg": 15.0,
        "cap_interpretation": {
            "15": "FORMAL_TASK_G_V2",
            "10/20/25/30": "COUNTERFACTUAL_RELAXATION",
        },
        "controller": "C_revision, unchanged; no attitude governor was added",
        "scan_type": "post_hoc_observational_admissibility_filter",
        "force_targets_N": list(FORCES),
        "results": results,
        "static_bound_table": [
            {"cap_deg": cap, "mu": MU, "max_static_normal_force_N": static_bound(cap)}
            for cap in CAPS
        ],
        "interpretation": {
            "causal_limit": (
                "The scan cannot identify a causal contribution of 'more allowed horizontal "
                "thrust' because the trajectory is unchanged. It only shows whether the "
                "observed force samples are admissible at a given cap."
            ),
            "15_deg_10N": next(r for r in results if r["force_target_N"] == 10.0 and r["cap_deg"] == 15.0),
        },
    }
    (REPORTS / "P12_3_COUNTERFACTUAL.json").write_text(json.dumps(payload, indent=2), encoding="utf-8")
    keys = ["force_target_N", "cap_deg", "label", "n_samples", "fraction", "force_mean_N",
            "force_min_N", "force_max_N", "force_mae_N", "force_rmse_N", "max_att_deg",
            "tracking_within_2N", "static_bound_from_cap_N", "actual_full_hold_att_max_deg"]
    with (REPORTS / "P12_3_COUNTERFACTUAL.csv").open("w", encoding="utf-8") as f:
        f.write(",".join(keys) + "\n")
        for r in csv_rows:
            f.write(",".join(str(r.get(k, "")) for k in keys) + "\n")


if __name__ == "__main__":
    main()
