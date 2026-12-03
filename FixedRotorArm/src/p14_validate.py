"""P14 read-back validation and stage acceptance."""
from __future__ import annotations

import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
REPORTS = ROOT / "reports"
MODEL = ROOT / "models" / "fra_model.xml"
EXPECTED_SHA = "9ffc6e80b887cb579868b026e2b83414e2f9405ae7a171b3e5d6a8c0e5c24c1a"


def sha(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def main() -> None:
    required = [
        "P14_0_AUDIT.json", "P14_0_AUDIT.md",
        "P14_1_COM.json", "P14_1_COM.md",
        "P14_2_BOUND.json", "P14_2_BOUND.md",
        "P14_3_RECOVERY.json", "P14_3_RECOVERY.md",
        "P14_4_BASELINE.json", "P14_4_BASELINE.md",
        "P14_5_DECISION.json", "P14_REPORT.md",
    ]
    missing = [f for f in required if not (REPORTS / f).exists()]
    json_errors = {}
    loaded = {}
    for f in required:
        if not f.endswith(".json"):
            continue
        try:
            loaded[f] = json.loads((REPORTS / f).read_text(encoding="utf-8"))
        except Exception as exc:  # noqa: BLE001
            json_errors[f] = repr(exc)

    p140 = loaded.get("P14_0_AUDIT.json", {})
    p141 = loaded.get("P14_1_COM.json", {})
    p142 = loaded.get("P14_2_BOUND.json", {})
    p143 = loaded.get("P14_3_RECOVERY.json", {})
    p144 = loaded.get("P14_4_BASELINE.json", {})
    p145 = loaded.get("P14_5_DECISION.json", {})
    p13v = json.loads((REPORTS / "P13_VALIDATION.json").read_text(encoding="utf-8"))
    report = (REPORTS / "P14_REPORT.md").read_text(encoding="utf-8")

    checks = {
        "required_files_present": not missing,
        "json_parse_ok": not json_errors,
        "model_sha_matches": sha(MODEL) == EXPECTED_SHA,
        "p13_validation_still_pass": bool(p13v.get("PASS")),
        "p13_original_files_present": all((REPORTS / f).exists() for f in (
            "P13_0_FREEZE.json", "P13_1_DIRECTIONAL.json", "P13_2_CONTACT_CONSISTENCY.json",
            "P13_3_TASK_BOUNDS.json", "P13_4_FULL_SEARCH.json", "P13_5_RECOVERY.json",
            "P13_6_DECISION.json", "P13_REPORT.md", "P13_STAGE_ACCEPTANCE.json",
        )),
        "p130_sampling_mismatch_confirmed": bool(p140.get("p13_1_mismatch_confirmed")),
        "p130_effective_unique_13": p140.get("duplicate_audit", {}).get("effective_distinct_count") == 13,
        "p141_com_matches": bool(p141.get("flags", {}).get("rho_matches_mujoco")),
        "p141_velocity_matches": bool(p141.get("flags", {}).get("velocity_matches_mujoco")),
        "p141_outer_exceeds_threshold": bool(p141.get("flags", {}).get("outer_width_exceeds_required_range")),
        "p142_dv_matches_requested": bool(p142.get("derivation", {}).get("delta_psi_dot_matches_requested")),
        "p142_range_matches_requested": bool(p142.get("derivation", {}).get("range_matches_requested")),
        "p142_numeric_recheck_matches": bool(
            p142.get("derivation", {}).get("independent_checks", {}).get("constant_acceleration_grid_min_matches")
        ),
        "p143_no_full_witness": p143.get("summary", {}).get("full_task_pass_count") == 0,
        "p143_no_060_s_release": not bool(p143.get("summary", {}).get("any_release_with_at_least_0p60_s")),
        "p144_not_run_budget_stop": p144.get("status") == "NOT_RUN_BUDGET_STOP",
        "p145_final_C": p145.get("FINAL_VERDICT") == "C_BOUND_INCONCLUSIVE",
        "p145_no_A_B": not bool(p145.get("A_SOUND_NECESSARY_CONDITION_EXCLUSION"))
        and not bool(p145.get("B_FULL_DYNAMIC_WITNESS_FOUND")),
        "p145_stop_triggered": bool(p145.get("STOP_RULE_TRIGGERED")),
        "certified_false": p145.get("certified") is False,
        "px4_native_false": p145.get("px4_native_baseline") is False,
        "report_mentions_C_and_limits": all(s in report for s in (
            "C_BOUND_INCONCLUSIVE", "certified=false", "P14.4", "NO_WITNESS_FOUND",
        )),
    }
    passed = all(checks.values())
    validation = {
        "stage": "P14_VALIDATION",
        "PASS": bool(passed),
        "checks": checks,
        "missing": missing,
        "json_errors": json_errors,
        "model_sha256": sha(MODEL),
        "p14_outer_range_m": p141.get("psi_outer_interval", {}).get("total_width_m"),
        "p14_required_range_m": 0.04432,
        "note": "Read-back validation only; it does not assert global physical infeasibility.",
    }
    (REPORTS / "P14_VALIDATION.json").write_text(json.dumps(validation, indent=2), encoding="utf-8")
    acceptance = {
        "stage": "P14_STAGE_ACCEPTANCE",
        "P14_COMPLETE": bool(passed),
        "FINAL_VERDICT": "C_BOUND_INCONCLUSIVE",
        "FULL_TASK_G_V2": "UNRESOLVED",
        "FULL_DYNAMIC_WITNESS_FOUND": False,
        "NO_WITNESS_FOUND": True,
        "NO_WITNESS_SCOPE": "P13 finite candidate replay; not global",
        "SOUND_NECESSARY_CONDITION_ESTABLISHED": True,
        "SOUND_EXCLUSION_ESTABLISHED": False,
        "OUTER_PSI_RANGE_M": p141.get("psi_outer_interval", {}).get("total_width_m"),
        "REQUIRED_PSI_RANGE_M": 0.04432,
        "P14_0_DEFECTS_RECORDED": True,
        "P13_EVIDENCE_PRESERVED": True,
        "P14_4_BASELINE": "NOT_RUN_BUDGET_STOP",
        "STOP_RULE_TRIGGERED": True,
        "certified": False,
        "PX4_NATIVE_BASELINE": False,
        "validation_pass": bool(passed),
        "validation_file": "reports/P14_VALIDATION.json",
        "artifacts": required + ["P14_VALIDATION.json", "P14_STAGE_ACCEPTANCE.json"],
    }
    (REPORTS / "P14_STAGE_ACCEPTANCE.json").write_text(json.dumps(acceptance, indent=2), encoding="utf-8")
    print(json.dumps({"PASS": bool(passed), "checks": checks}, indent=2))


if __name__ == "__main__":
    main()
