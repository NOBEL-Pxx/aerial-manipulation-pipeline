"""P8.6: re-count contact capability with a sustained-contact criterion.

P7.5's legacy 14/12/10 counts are preserved as-is. This script re-runs the
same 36 cases only to add a stricter, explicitly defined contact interval test.
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

import fra_lib as fl
import p7_core as pc

OUT = Path(__file__).resolve().parents[1] / "reports"
OUT.mkdir(exist_ok=True)

VARIANTS = ["soft", "nominal", "stiff"]
SPEEDS = [0.02, 0.05, 0.10]
MIN_FORCE = 5.0
MAX_FORCE = fl.CONTACT_FORCE_SAFE_MAX
MIN_DURATION = 0.20


def classify_legacy(r: dict) -> str:
    if r["max_contact_force_N"] <= 0.0:
        return "NO_CONTACT"
    if r["max_contact_force_N"] > MAX_FORCE:
        return "UNSAFE_CONTACT"
    if r["contact_effective"]:
        return "SAFE_EFFECTIVE_OPERATION"
    if r["safety_ok"]:
        return "SAFE_BUT_NO_EFFECTIVE_OPERATION"
    return "SAFE_FORCE_BUT_TASK_OR_GEOMETRY_FAIL"


def interval_stats(log: list[dict], dt: float) -> tuple[bool, float, int, float]:
    """Return (qualifies, longest_duration_s, longest_samples, max_force_in_interval)."""
    best_len = 0
    best_force = 0.0
    cur_len = 0
    cur_force = 0.0
    for row in log:
        # Operating link l2 against wall; l1 (non-operating part) must stay clear;
        # base must not touch. Force is the summed wall contact normal force.
        ok = (bool(row.get("l2_contact", False))
              and not bool(row.get("l1_contact", False))
              and not bool(row.get("base_contact", False))
              and MIN_FORCE <= float(row["sum_normal_force_N"]) <= MAX_FORCE)
        if ok:
            cur_len += 1
            cur_force = max(cur_force, float(row["sum_normal_force_N"]))
            if cur_len > best_len:
                best_len = cur_len
                best_force = cur_force
        else:
            cur_len = 0
            cur_force = 0.0
    longest = best_len * dt
    return best_len * dt >= MIN_DURATION - 1e-12, longest, best_len, best_force


def main() -> None:
    rows = []
    for variant in VARIANTS:
        for speed in SPEEDS:
            for mode in "ABCD":
                r = pc.simulate(mode, "contact_safe", arm_mass_kg=0.55,
                                approach_speed=speed, contact_variant=variant,
                                collect_log=True)
                log = r.pop("_log")
                qualifies, longest, samples, max_f = interval_stats(log, fl.DT)
                legacy = classify_legacy(r)
                # Additional strict conditions: final task tolerance and global safety.
                qualifies = bool(qualifies and r["task_success"] and r["safety_ok"])
                rows.append({
                    "variant": variant, "speed": speed, "mode": mode,
                    "legacy_class": legacy,
                    "task_success": r["task_success"],
                    "safety_ok": r["safety_ok"],
                    "pos_error_final_m": r["pos_error_final_m"],
                    "max_contact_force_N": r["max_contact_force_N"],
                    "sustained_contact_qualifies": qualifies,
                    "longest_sustained_s": longest,
                    "longest_samples": samples,
                    "max_force_in_qualified_interval_N": max_f,
                    "operating_link": "l2_geom",
                    "nonoperating_link": "l1_geom",
                    "base_contact_excluded": True,
                })
                print(variant, speed, mode, legacy, qualifies, round(longest, 3), flush=True)

    new_counts = {
        "P8_6_SUSTAINED_EFFECTIVE_CONTACT": sum(1 for r in rows if r["sustained_contact_qualifies"]),
        "P7_LEGACY_SAFE_EFFECTIVE_OPERATION": 14,
        "P7_LEGACY_SAFE_BUT_NO_EFFECTIVE_OPERATION": 12,
        "P7_LEGACY_UNSAFE_CONTACT": 10,
    }
    payload = {
        "description": "P8.6 independent sustained effective-contact recount",
        "certified": False,
        "PX4_NATIVE_BASELINE": False,
        "criterion": {
            "min_duration_s": MIN_DURATION,
            "force_band_N": [MIN_FORCE, MAX_FORCE],
            "operating_link": "l2_geom (end link)",
            "nonoperating_link_must_not_contact": "l1_geom (upper arm)",
            "base_contact_forbidden": True,
            "task_success_required": True,
            "safety_ok_required": True,
            "note": "This is stricter than P7.5 and does not modify its counts. The model has only two arm geoms; l1 is treated as the non-operating upper link.",
        },
        "P7_legacy_counts_unchanged": {"SAFE_EFFECTIVE_OPERATION": 14,
                                       "SAFE_BUT_NO_EFFECTIVE_OPERATION": 12,
                                       "UNSAFE_CONTACT": 10},
        "counts": new_counts,
        "rows": rows,
    }
    (OUT / "P8_6_CONTACT_RECOUNT.json").write_text(json.dumps(payload, ensure_ascii=False, indent=2),
                                                   encoding="utf-8")
    print("counts", new_counts)
    print("written")


if __name__ == "__main__":
    main()
