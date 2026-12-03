"""P8.3b: small random initial-state perturbation around the mass-phase boundary."""
from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np

import p7_core as pc

OUT = Path(__file__).resolve().parents[1] / "reports"
OUT.mkdir(exist_ok=True)

CONDITIONS = [
    {"mass_kg": 0.40, "phase_rad": 4.189, "why": "original fails / smooth succeeds"},
    {"mass_kg": 0.45, "phase_rad": 0.0, "why": "original fails / smooth succeeds"},
    {"mass_kg": 0.50, "phase_rad": 0.0, "why": "smooth B/C only"},
    {"mass_kg": 0.55, "phase_rad": 4.189, "why": "C2 reference point"},
]
PROTOCOLS = [("original", "original", 0.20), ("smooth", "smooth", 0.20)]
MODES = ["B", "C"]
SEEDS = list(range(5))


def wilson(k: int, n: int, z: float = 1.959963984540054) -> tuple[float, float]:
    if n == 0:
        return float("nan"), float("nan")
    p = k / n
    den = 1 + z * z / n
    center = (p + z * z / (2 * n)) / den
    half = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / den
    return max(0.0, center - half), min(1.0, center + half)


def main() -> None:
    payload = {
        "description": "P8.3b boundary perturbation; paired perturbations across protocols",
        "certified": False,
        "PX4_NATIVE_BASELINE": False,
        "perturbation": {"q_rad": 0.02, "qd_rad_s": 0.05, "base_m": 0.005},
        "runs": [],
        "summary": [],
    }
    for cond in CONDITIONS:
        for seed in SEEDS:
            rng = np.random.default_rng(seed + 100)
            q0 = rng.uniform(-0.02, 0.02, 3)
            qd0 = rng.uniform(-0.05, 0.05, 3)
            b0 = rng.uniform(-0.005, 0.005, 3)
            for proto_id, ref_mode, ramp in PROTOCOLS:
                for mode in MODES:
                    s = pc.simulate(mode, "fast_arm", duration=3.0,
                                    arm_mass_kg=cond["mass_kg"],
                                    joint_freq_hz=2.0, phase=cond["phase_rad"],
                                    ref_mode=ref_mode, smooth_ramp_s=ramp,
                                    initial_q_offset=q0, initial_qd_offset=qd0,
                                    initial_base_offset=b0)
                    payload["runs"].append({
                        "mass_kg": cond["mass_kg"], "phase_rad": cond["phase_rad"],
                        "protocol": proto_id, "mode": mode, "seed": seed,
                        "q_offset": q0.tolist(), "qd_offset": qd0.tolist(),
                        "base_offset": b0.tolist(),
                        "task_success": s["task_success"],
                        "safety_ok": s["safety_ok"],
                        "max_base_pos_error_m": s["max_base_pos_error_m"],
                        "max_base_attitude_deg": s["max_base_attitude_deg"],
                        "first_att_gt15_s": s["first_events_s"].get("first_att_gt15"),
                        "task_error": s["task_error"],
                    })
                    print(cond["mass_kg"], cond["phase_rad"], proto_id, mode, seed,
                          s["task_success"], round(s["max_base_attitude_deg"], 1), flush=True)
    for cond in CONDITIONS:
        for proto in ["original", "smooth"]:
            rows = [r for r in payload["runs"] if r["mass_kg"] == cond["mass_kg"]
                    and r["phase_rad"] == cond["phase_rad"] and r["protocol"] == proto]
            k = sum(1 for r in rows if r["task_success"])
            lo, hi = wilson(k, len(rows))
            payload["summary"].append({
                "mass_kg": cond["mass_kg"], "phase_rad": cond["phase_rad"],
                "protocol": proto, "success_count": k, "n": len(rows),
                "success_rate": k / len(rows),
                "wilson95_low": lo, "wilson95_high": hi,
                "min_att_deg": min(r["max_base_attitude_deg"] for r in rows),
                "max_att_deg": max(r["max_base_attitude_deg"] for r in rows),
            })
    (OUT / "P8_3B_PERTURBATION.json").write_text(
        json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
    print("written")


if __name__ == "__main__":
    main()
