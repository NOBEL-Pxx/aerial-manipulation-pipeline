"""P12.4: finite-horizon momentum/impulse bound and a small point-mass witness
search.  This is deliberately separate from a full MuJoCo Task G-v2 witness.
"""
from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[1]
REPORTS = ROOT / "reports"
REPORTS.mkdir(parents=True, exist_ok=True)

M = 2.15
G = 9.81
MG = M * G
THETA = math.radians(15.0)
COT = 1.0 / math.tan(THETA)
MU = 0.50
T_HOLD = 0.40
H = 0.05
FORCES = (5.0, 8.0, 10.0, 12.0)
STATIC_BOUND = MG / (COT - MU)


def bounds(fn: float) -> dict[str, Any]:
    tv = fn * COT
    fric_down = MU * fn
    net_up = tv - MG - fric_down
    a = net_up / M
    if fn <= STATIC_BOUND:
        min_half_window = 0.0
        static_feasible = True
    else:
        min_half_window = a * T_HOLD ** 2 / 16.0
        static_feasible = False
    return {
        "fn_N": fn,
        "vertical_thrust_min_N": tv,
        "horizontal_thrust_min_N": fn,
        "total_thrust_min_N": math.hypot(fn, tv),
        "tilt_deg": math.degrees(math.atan2(fn, tv)),
        "friction_down_max_N": fric_down,
        "vertical_net_up_N": net_up,
        "vertical_acceleration_m_s2": a,
        "static_feasible": static_feasible,
        "minimal_required_half_window_for_constant_Fn_m": min_half_window,
        "fits_0p05m_half_window": bool(min_half_window <= H + 1e-12),
        "normal_impulse_Ns": fn * T_HOLD,
    }


def point_mass_witness(fn: float) -> dict[str, Any]:
    b = bounds(fn)
    if b["static_feasible"]:
        return {
            "fn_N": fn, "status": "STATIC_FEASIBLE_NO_DYNAMIC_WITNESS_NEEDED",
            "reason": "Fn is below the 15 deg static bound; the 5 N equilibrium covers this force.",
        }
    if b["minimal_required_half_window_for_constant_Fn_m"] > H + 1e-12:
        return {
            "fn_N": fn, "status": "CONSTANT_FORCE_POINT_MASS_NO_WITNESS",
            "reason": "constant vertical acceleration excursion exceeds the 0.05 m half-window",
        }
    a = b["vertical_acceleration_m_s2"]
    v0 = -a * T_HOLD / 2.0
    vT = v0 + a * T_HOLD
    e0 = H if a >= 0.0 else -H
    eT = e0 + v0 * T_HOLD + 0.5 * a * T_HOLD ** 2
    emid = e0 + v0 * (T_HOLD / 2.0) + 0.5 * a * (T_HOLD / 2.0) ** 2
    return {
        "fn_N": fn,
        "status": "DYNAMIC_WITNESS_FOUND_SIMPLIFIED_POINT_MASS",
        "scope": "point-mass vertical channel only; no arm, no attitude moment, no retreat",
        "e0_m": e0, "v0_m_s": v0, "eT_m": eT, "vT_m_s": vT,
        "min_e_m": min(e0, emid, eT), "max_e_m": max(e0, emid, eT),
        "within_0p05_m": bool(max(e0, emid, eT) <= H + 1e-12
                               and min(e0, emid, eT) >= -H - 1e-12),
        "note": "This is not a full Task G-v2 witness; it only checks the vertical double integrator.",
    }


def minimum_force_witness() -> dict[str, Any]:
    """The lowest force in the allowed 8-12 N band that fits the vertical window."""
    for fn in (8.0, 10.0, 12.0):
        w = point_mass_witness(fn)
        if w["status"] == "DYNAMIC_WITNESS_FOUND_SIMPLIFIED_POINT_MASS":
            return {"force_N": fn, "witness": w}
    return {"force_N": None, "witness": None}


def main() -> None:
    records = [bounds(f) for f in FORCES]
    witnesses = [point_mass_witness(f) for f in (5.0, 8.0, 10.0, 12.0)]
    minw = minimum_force_witness()
    payload = {
        "stage": "P12.4", "certified": False, "px4_native_baseline": False,
        "model": "2.15 kg point-mass vertical channel; full MuJoCo not searched here",
        "hold_window_s": 0.4, "base_half_window_m": H,
        "assumptions": [
            "normal force is constant in the reduced model",
            "rotor thrust axis is 15 deg from vertical",
            "wall friction is fully available downward (the direction that minimizes upward acceleration)",
            "base vertical position is constrained to +/- 0.05 m; no velocity bound is specified in Task G-v2",
        ],
        "bounds": records,
        "point_mass_search": witnesses,
        "minimum_allowed_band_witness": minw,
        "full_task_g_v2_dynamic_status": "NO_DYNAMIC_WITNESS_FOUND",
        "full_multibody_search_performed": False,
        "full_task_status_note": (
            "No full 4.2 s multibody witness was found in the existing C trajectories or in the "
            "reduced point-mass search. This is not an exhaustive multibody search and not a "
            "proof of infeasibility."
        ),
        "proven_infeasible_under_assumptions": {
            "constant_10N_point_mass": True,
            "constant_12N_point_mass": True,
            "full_task_g_v2": False,
            "reason": (
                "The constant-10/12 N vertical acceleration needs a half-window larger than "
                "0.05 m for 0.4 s; this is a point-mass bound, not a full multibody proof. "
                "At 8 N the point-mass channel fits, so the full task remains unresolved."
            ),
        },
        "interpretation": (
            "Static 10 N is impossible, but the 8 N end of the allowed band has a point-mass "
            "vertical-momentum witness.  No full MuJoCo witness was found and no full "
            "Task G-v2 infeasibility proof is claimed.  Velocity bounds are not in Task G-v2; "
            "a future independent task would need to specify them."
        ),
    }
    (REPORTS / "P12_4_DYNAMIC.json").write_text(json.dumps(payload, indent=2), encoding="utf-8")
    with (REPORTS / "P12_4_DYNAMIC.csv").open("w", encoding="utf-8") as f:
        f.write("fn_N,total_thrust_min_N,a_z_m_s2,min_half_window_m,fits,witness_status\n")
        for r, w in zip(records, witnesses):
            f.write(f"{r['fn_N']},{r['total_thrust_min_N']},{r['vertical_acceleration_m_s2']},"
                    f"{r['minimal_required_half_window_for_constant_Fn_m']},{r['fits_0p05m_half_window']},"
                    f"{w['status']}\n")
    print(json.dumps({"bounds": records, "minw": minw}, indent=2))


if __name__ == "__main__":
    main()
