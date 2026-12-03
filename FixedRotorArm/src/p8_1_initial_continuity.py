"""P8.1: C1/C2 initial-state and reference-continuity audit."""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

import p7_core as pc

OUT = Path(__file__).resolve().parents[1] / "reports"
OUT.mkdir(exist_ok=True)

CONDITIONS = [
    {"id": "C1_030kg_2p0Hz", "arm_mass_kg": 0.30, "freq_hz": 2.0, "phase_rad": 0.0},
    {"id": "C2_055kg_2p0Hz", "arm_mass_kg": 0.55, "freq_hz": 2.0, "phase_rad": 4.19},
]
PROTOCOLS = [
    {"id": "original", "ref_mode": "original", "smooth_ramp_s": None},
    {"id": "smooth", "ref_mode": "smooth", "smooth_ramp_s": 0.20},
]
MODES = ["A", "B", "C", "D"]
WINDOW_S = 0.30


def main() -> None:
    payload = {
        "description": "C1/C2 original vs smooth-start reference; no new controller; MuJoCo prototype only",
        "certified": False,
        "PX4_NATIVE_BASELINE": False,
        "smooth_ramp_s": 0.20,
        "window_s": WINDOW_S,
        "conditions": [],
    }
    for cond in CONDITIONS:
        cond_out = {"condition": cond, "protocols": []}
        for proto in PROTOCOLS:
            proto_out = {"protocol": proto["id"], "smooth_ramp_s": proto["smooth_ramp_s"], "runs": []}
            for mode in MODES:
                s = pc.simulate(
                    mode, "fast_arm", duration=3.0,
                    arm_mass_kg=cond["arm_mass_kg"],
                    joint_freq_hz=cond["freq_hz"],
                    phase=cond["phase_rad"],
                    ref_mode=proto["ref_mode"],
                    smooth_ramp_s=proto["smooth_ramp_s"] if proto["smooth_ramp_s"] is not None else 0.20,
                )
                log = s["_log"]
                win = [r for r in log if r["t"] <= WINDOW_S + 1e-12]
                proto_out["runs"].append({
                    "mode": mode,
                    "task_success": s["task_success"],
                    "task_error": s["task_error"],
                    "flight_stable": s["flight_stable"],
                    "safety_ok": s["safety_ok"],
                    "max_base_pos_error_m": s["max_base_pos_error_m"],
                    "max_base_attitude_deg": s["max_base_attitude_deg"],
                    "initial_reference_error_rad": s["initial_reference_error_rad"],
                    "first_events_s": s["first_events_s"],
                    "window": {
                        "t": [r["t"] for r in win],
                        "q": [r["q"] for r in win],
                        "qd": [r["qd"] for r in win],
                        "qdd": [r["qdd"] for r in win],
                        "q_des": [r["q_des"] for r in win],
                        "qd_des": [r["qd_des"] for r in win],
                        "qdd_des": [r["qdd_des"] for r in win],
                        "max_base_attitude_deg": float(max(r["base_att_deg"] for r in win)),
                        "max_base_omega_norm": float(max(np.linalg.norm(r["base_omega"]) for r in win)),
                        "first_safety_violation": s["first_events_s"].get("first_safety_violation"),
                    },
                })
                print(cond["id"], proto["id"], mode, s["task_success"], round(s["task_error"], 4))
            cond_out["protocols"].append(proto_out)
        payload["conditions"].append(cond_out)
    (OUT / "P8_1_INITIAL_CONTINUITY.json").write_text(
        json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
    print("written")


if __name__ == "__main__":
    main()
