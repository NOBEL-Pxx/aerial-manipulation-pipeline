"""P8.3: minimum mass-phase transition scan at 2.0 Hz."""
from __future__ import annotations

import json
from pathlib import Path

import p7_core as pc

OUT = Path(__file__).resolve().parents[1] / "reports"
OUT.mkdir(exist_ok=True)

MASSES = [0.30, 0.40, 0.45, 0.50, 0.55]
PHASES = [0.0, 2.094, 4.189]
MODES = ["A", "B", "C", "D"]
PROTOCOLS = [("original", "original", 0.20), ("smooth", "smooth", 0.20)]
FREQ = 2.0


def main() -> None:
    payload = {
        "description": "P8.3 mass-phase transition scan, 2.0 Hz, deterministic phases",
        "certified": False,
        "PX4_NATIVE_BASELINE": False,
        "masses_kg": MASSES,
        "phases_rad": PHASES,
        "freq_hz": FREQ,
        "protocols": ["original", "smooth"],
        "runs": [],
        "transition": {},
    }
    for mass in MASSES:
        for phase in PHASES:
            for proto_id, ref_mode, ramp in PROTOCOLS:
                for mode in MODES:
                    s = pc.simulate(mode, "fast_arm", duration=3.0, arm_mass_kg=mass,
                                    joint_freq_hz=FREQ, phase=phase, ref_mode=ref_mode,
                                    smooth_ramp_s=ramp)
                    ev = s["first_events_s"]
                    payload["runs"].append({
                        "mass_kg": mass, "phase_rad": phase, "protocol": proto_id,
                        "mode": mode, "ref_mode": ref_mode,
                        "task_success": s["task_success"],
                        "flight_stable": s["flight_stable"],
                        "safety_ok": s["safety_ok"],
                        "max_base_pos_error_m": s["max_base_pos_error_m"],
                        "max_base_attitude_deg": s["max_base_attitude_deg"],
                        "joint_sat_fraction": s["joint_sat_fraction"],
                        "qvel_exceed_fraction": s["qvel_exceed_fraction"],
                        "thrust_sat_fraction": s["thrust_sat_fraction"],
                        "first_failure_s": ev.get("first_any_loss"),
                        "first_att_gt10_s": ev.get("first_att_gt10"),
                        "first_att_gt15_s": ev.get("first_att_gt15"),
                        "first_tau_sat_s": ev.get("first_tau_sat"),
                        "first_motor_sat_s": ev.get("first_motor_sat"),
                        "first_safety_violation_s": ev.get("first_safety_violation"),
                        "task_error": s["task_error"],
                    })
                    print(mass, phase, proto_id, mode, s["task_success"],
                          round(s["max_base_pos_error_m"], 3))
    # Summarize success per (mass, phase, protocol) over A-D.
    for mass in MASSES:
        for phase in PHASES:
            for proto in ["original", "smooth"]:
                rows = [r for r in payload["runs"] if r["mass_kg"] == mass
                        and r["phase_rad"] == phase and r["protocol"] == proto]
                payload["transition"].setdefault(proto, []).append({
                    "mass_kg": mass, "phase_rad": phase,
                    "success_modes": [r["mode"] for r in rows if r["task_success"]],
                    "success_count": sum(1 for r in rows if r["task_success"]),
                    "safe_count": sum(1 for r in rows if r["safety_ok"]),
                    "max_base_pos_error_m": max(r["max_base_pos_error_m"] for r in rows),
                })
    (OUT / "P8_3_MASS_PHASE.json").write_text(json.dumps(payload, ensure_ascii=False, indent=2),
                                              encoding="utf-8")
    print("written")


if __name__ == "__main__":
    main()
