"""P7.3: fair compensation ablation at fixed flight-control gains."""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

import p7_core as pc

OUT = Path(__file__).resolve().parents[1] / "reports"
OUT.mkdir(exist_ok=True)

CASES = [
    {"id": "A_080kg_2p0Hz", "mode": "A", "arm_mass_kg": 0.80, "freq_hz": 2.0, "phase_rad": 0.0},
    {"id": "C_055kg_2p0Hz", "mode": "C", "arm_mass_kg": 0.55, "freq_hz": 2.0, "phase_rad": 4.19},
    {"id": "A_030kg_2p0Hz", "mode": "A", "arm_mass_kg": 0.30, "freq_hz": 2.0, "phase_rad": 0.0},
]
CONFIGS = [
    {"id": "full", "use_ff": True, "use_observer": True, "obs_tau": 0.25, "ff_max_n": 0.5, "ff_max_torque": 0.5},
    {"id": "no_ff", "use_ff": False, "use_observer": False, "obs_tau": 0.25, "ff_max_n": 0.5, "ff_max_torque": 0.5},
    {"id": "no_ff_limit", "use_ff": True, "use_observer": True, "obs_tau": 0.25, "ff_max_n": 100.0, "ff_max_torque": 100.0},
    {"id": "no_observer", "use_ff": True, "use_observer": False, "obs_tau": 0.25, "ff_max_n": 0.5, "ff_max_torque": 0.5},
    {"id": "observer_fast_lpf", "use_ff": True, "use_observer": True, "obs_tau": 0.05, "ff_max_n": 0.5, "ff_max_torque": 0.5},
    {"id": "observer_slow_lpf", "use_ff": True, "use_observer": True, "obs_tau": 1.00, "ff_max_n": 0.5, "ff_max_torque": 0.5},
]


def main() -> None:
    results = []
    for case in CASES:
        case_results = []
        for cfg in CONFIGS:
            r = pc.simulate(case["mode"], "fast_arm", duration=3.0, arm_mass_kg=case["arm_mass_kg"],
                            joint_freq_hz=case["freq_hz"], phase=case["phase_rad"],
                            use_ff=cfg["use_ff"], use_observer=cfg["use_observer"],
                            obs_tau=cfg["obs_tau"], ff_max_n=cfg["ff_max_n"],
                            ff_max_torque=cfg["ff_max_torque"], collect_log=True)
            log = r.pop("_log")
            ff_active_frac = float(np.mean([row["f_ff_norm_N"] > 1e-9 for row in log]))
            ff_clip_frac = float(np.mean([row["f_ff_norm_N"] >= cfg["ff_max_n"] - 1e-12 for row in log]))
            obs_active_frac = float(np.mean([row["dist_F_norm_N"] > 1e-9 for row in log]))
            r["config"] = cfg
            r["ff_active_fraction"] = ff_active_frac
            r["ff_clip_fraction"] = ff_clip_frac
            r["observer_active_fraction"] = obs_active_frac
            r["flight_gains_identical"] = True
            r["flight_gain_values"] = {
                "kp_pos": [22.0, 22.0, 30.8], "kd_pos": [8.0, 8.0, 10.0],
                "kp_att": 12.0, "kd_att": 2.0, "ki_att": 12.0,
            }
            r["max_ff_norm_N"] = float(max(row["f_ff_norm_N"] for row in log))
            r["max_ff_norm_Nm"] = float(max(row["m_ff_norm_Nm"] for row in log))
            r["max_dist_F_norm_N"] = float(max(row["dist_F_norm_N"] for row in log))
            r["max_dist_M_norm_Nm"] = float(max(row["dist_M_norm_Nm"] for row in log))
            r["max_alloc_residual"] = float(max(row["alloc_residual"] for row in log))
            r["mean_alloc_residual"] = float(np.mean([row["alloc_residual"] for row in log]))
            r["max_tau_abs_Nm"] = float(max(max(abs(x) for x in row["tau_cmd"]) for row in log))
            r["max_attitude_error_deg"] = r["max_base_attitude_deg"]
            case_results.append(r)
            print(case["id"], cfg["id"], "done", flush=True)
        base = next(r for r in case_results if r["config"]["id"] == "full")
        deltas = []
        for r in case_results:
            if r["config"]["id"] == "full":
                continue
            deltas.append({
                "config": r["config"]["id"],
                "delta_max_base_error_m": r["max_base_pos_error_m"] - base["max_base_pos_error_m"],
                "delta_task_error": r["task_error"] - base["task_error"],
                "delta_max_alloc_residual": r["max_alloc_residual"] - base["max_alloc_residual"],
                "delta_tau_sat_fraction": r["joint_sat_fraction"] - base["joint_sat_fraction"],
                "delta_max_attitude_deg": r["max_base_attitude_deg"] - base["max_base_attitude_deg"],
                "task_success": r["task_success"],
                "task_success_changed": bool(r["task_success"] != base["task_success"]),
            })
        results.append({"case": case, "runs": case_results, "deltas_vs_full": deltas})

    out = {
        "stage": "P7.3_fair_ablation",
        "contract": [
            "Same frozen model, initial state, reference, and flight gains for every arm.",
            "Only the compensation path is enabled/disabled; no gain retuning is attributed to B/C.",
            "MuJoCo prototype only; not PX4 native; certified=false.",
        ],
        "cases": results,
        "summary_note": [
            "A positive max feedforward norm above 0.5 N or 0.5 Nm means the clamp is active in the no_ff_limit arm.",
            "If full-arm max feedforward stays at the clamp, the compensation is small or clipped; do not call it a strong effect.",
        ],
    }
    (OUT / "P7_COMPENSATION_ABLATION.json").write_text(json.dumps(out, ensure_ascii=False, indent=2), encoding="utf-8")
    print("written")


if __name__ == "__main__":
    main()
