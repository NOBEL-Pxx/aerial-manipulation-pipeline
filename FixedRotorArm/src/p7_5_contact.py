"""P7.5: separate contact safety from effective manipulation (soft/nominal/stiff)."""
from __future__ import annotations

import json
from pathlib import Path

import p7_core as pc
import fra_lib as fl

OUT = Path(__file__).resolve().parents[1] / "reports"
OUT.mkdir(exist_ok=True)

VARIANTS = ["soft", "nominal", "stiff"]
SPEEDS = [0.02, 0.05, 0.10]


def classify(r: dict) -> str:
    if r["max_contact_force_N"] <= 0.0:
        return "NO_CONTACT"
    if r["max_contact_force_N"] > fl.CONTACT_FORCE_SAFE_MAX:
        return "UNSAFE_CONTACT"
    if r["contact_effective"]:
        return "SAFE_EFFECTIVE_OPERATION"
    if r["safety_ok"]:
        return "SAFE_BUT_NO_EFFECTIVE_OPERATION"
    return "SAFE_FORCE_BUT_TASK_OR_GEOMETRY_FAIL"


def main() -> None:
    rows = []
    for v in VARIANTS:
        for speed in SPEEDS:
            for mode in "ABCD":
                r = pc.simulate(mode, "contact_safe", arm_mass_kg=0.55,
                                approach_speed=speed, contact_variant=v, collect_log=True)
                r.pop("_log", None)
                r["approach_speed_cmd_m_s"] = speed
                r["contact_variant"] = v
                r["contact_class"] = classify(r)
                r["effective_force_threshold_N"] = pc.CONTACT_EFFECTIVE_MIN_N
                r["effective_duration_threshold_s"] = pc.CONTACT_EFFECTIVE_MIN_DURATION_S
                r["safety_force_threshold_N"] = fl.CONTACT_FORCE_SAFE_MAX
                rows.append(r)
                print(v, speed, mode, r["contact_class"], flush=True)

    counts = {}
    for r in rows:
        counts[r["contact_class"]] = counts.get(r["contact_class"], 0) + 1
    summary = {
        "stage": "P7.5_contact_safety_vs_operation",
        "contract": [
            "Contact safety threshold remains 30 N; effective-operation threshold is separate (>=5 N and >=0.20 s and final task tolerance).",
            "A low peak force does not imply an effective operation.",
            "MuJoCo prototype only; not PX4 native; certified=false.",
        ],
        "rows": rows,
        "counts": counts,
        "by_variant_speed_mode": {
            f"{v}/{s}/{m}": next(r for r in rows if r["contact_variant"] == v and r["approach_speed_cmd_m_s"] == s and r["mode"] == m)
            for v in VARIANTS for s in SPEEDS for m in "ABCD"
        },
    }
    (OUT / "P7_CONTACT_SEPARATION.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    print("counts", counts)
    print("written")


if __name__ == "__main__":
    main()
