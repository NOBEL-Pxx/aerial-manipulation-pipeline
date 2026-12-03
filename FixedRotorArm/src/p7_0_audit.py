"""P7.0: re-audit Gate 1 convergence with signed terminal error and split Gate 3."""
from __future__ import annotations

import json
import math
from pathlib import Path

OUT = Path(__file__).resolve().parents[1] / "reports"


def main() -> None:
    g1 = json.loads((OUT / "P6_GATE1_PHYSICS.json").read_text(encoding="utf-8"))
    ts = g1["checks"]["timestep_convergence"]
    states = ts["states"]
    z_ref = states[-1]["z_m"]
    rows = []
    for s in states:
        e = float(s["z_m"]) - z_ref
        rows.append({
            "dt": s["dt"], "steps": s["steps"], "z_m": s["z_m"],
            "z_reference_m": z_ref, "signed_terminal_error_m": e,
            "abs_error_m": abs(e), "orientation_error_rad": s["orientation_error_rad"],
        })
    orders = []
    for i in range(len(rows) - 1):
        e0, e1 = rows[i]["abs_error_m"], rows[i + 1]["abs_error_m"]
        dt0, dt1 = rows[i]["dt"], rows[i + 1]["dt"]
        if e1 == 0 or e0 == 0:
            orders.append(None)
        else:
            orders.append(math.log(e0 / e1) / math.log(dt0 / dt1))
    nonzero = [o for o in orders if o is not None]
    out = {
        "stage": "P7.0_convergence_and_gate_split",
        "gate1_original_passed": bool(g1.get("pass")),
        "gate1_record_kept": True,
        "signed_terminal": rows,
        "observed_order_sequence": orders,
        "observed_order_min": min(nonzero) if nonzero else None,
        "observed_order_max": max(nonzero) if nonzero else None,
        "asymptotic_order_last_nonzero": nonzero[-1] if nonzero else None,
        "interpretation": [
            "All terminal z errors have the same sign; using signed terminal error does not change the ratio direction.",
            "The observed order is not a clean second order: it rises from about 1.10 to about 1.58 before the last error reaches numerical zero.",
            "This re-audit does not change the frozen Gate 1 record and does not constitute a new certification.",
        ],
        "gate3_split": {
            "phenomenon_reproducibility": {
                "status": "PARTIAL",
                "evidence": "P6 Gate3 108 stability runs show repeated 3 Hz failures; but phases are deterministic, not random seeds.",
                "counts": {"n": 108, "task_fail": 72, "safe_fail": 38, "numeric_drift": 38, "saturation": 72},
            },
            "failure_mechanism_explainability": {
                "status": "PARTIAL",
                "evidence": "P7.2 event chain: joint torque saturation at t=0, attitude/tilt growth before metre-level drift; P7.3 shows feedforward path changes C-case outcome.",
                "not_claimed": "not a hardware failure mechanism and not an online controller proof",
            },
            "task_feasibility_vs_algorithm_capability": {
                "status": "PARTIAL",
                "evidence": "P7.4: C1 FEASIBLE_WITNESS_FOUND; C2 NO_WITNESS_FOUND; C3/C4/C5 REFERENCE_CONSTRAINT_VIOLATION.",
                "not_claimed": "NO_WITNESS_FOUND is not proof of infeasibility; no mature PX4 baseline and no full oracle.",
            },
        },
        "protocol_separation": {
            "P4_original_preregistration": {
                "arm_mass_kg": [0.30, 0.55, 0.80],
                "com_offset_m": [0.10, 0.20, 0.30],
                "phases_per_condition": "at least 5 initial phases",
                "fast_frequency_hz": [2.0, 3.0],
                "contact_penetration_mm": [0, 1, 2],
                "note": "Original pre-registration; not retroactively changed by P6 Gate2.",
            },
            "P6_gate3_exploratory_protocol": {
                "phases_per_condition": 3,
                "deterministic_phases_rad": [0.0, 2.094, 4.189],
                "com_offset_scan": False,
                "stability_frequency_hz": [0.5, 2.0, 3.0],
                "holdout": "0.65 kg / 2.5 Hz / phase 0.7",
                "contact_penetration_scan": False,
                "contact_speeds_m_s": [0.02, 0.05, 0.10],
                "note": "Exploratory after Gate 2 retuning; cannot be presented as the P4 pre-registered confirmation.",
            },
        },
        "scientific_gap_confirmed": False,
        "new_controller_added": False,
        "innovation_claimed": False,
        "certified": False,
        "PX4_NATIVE_BASELINE": False,
    }
    (OUT / "P7_0_AUDIT.json").write_text(json.dumps(out, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps({k: out[k] for k in ["observed_order_sequence", "observed_order_min", "observed_order_max"]}, ensure_ascii=False))
    print("written")


if __name__ == "__main__":
    main()
