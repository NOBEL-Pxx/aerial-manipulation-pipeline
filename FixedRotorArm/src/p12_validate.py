"""P12 final validation: read back all artifacts and check the decisive invariants."""
from __future__ import annotations

import csv
import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
REPORTS = ROOT / "reports"

REQUIRED = [
    "P12_0_PHYSICAL_AUDIT.json", "P12_0_PHYSICAL_AUDIT.md",
    "P12_1_STATIC.json", "P12_1_STATIC.csv", "P12_1_STATIC.md",
    "P12_2_SYNC.json", "P12_2_SYNC.csv", "P12_2_SYNC.md",
    "P12_3_COUNTERFACTUAL.json", "P12_3_COUNTERFACTUAL.csv", "P12_3_COUNTERFACTUAL.md",
    "P12_4_DYNAMIC.json", "P12_4_DYNAMIC.csv", "P12_4_DYNAMIC.md",
    "P12_5_BASELINE_GATE.json", "P12_5_BASELINE_GATE.md",
    "P12_REPORT.md", "P12_STAGE_ACCEPTANCE.json",
]


def main() -> None:
    missing = [n for n in REQUIRED if not (REPORTS / n).exists()]
    assert not missing, missing

    p120 = json.loads((REPORTS / "P12_0_PHYSICAL_AUDIT.json").read_text(encoding="utf-8"))
    p121 = json.loads((REPORTS / "P12_1_STATIC.json").read_text(encoding="utf-8"))
    p122 = json.loads((REPORTS / "P12_2_SYNC.json").read_text(encoding="utf-8"))
    p123 = json.loads((REPORTS / "P12_3_COUNTERFACTUAL.json").read_text(encoding="utf-8"))
    p124 = json.loads((REPORTS / "P12_4_DYNAMIC.json").read_text(encoding="utf-8"))
    p125 = json.loads((REPORTS / "P12_5_BASELINE_GATE.json").read_text(encoding="utf-8"))
    acc = json.loads((REPORTS / "P12_STAGE_ACCEPTANCE.json").read_text(encoding="utf-8"))

    static = {str(r["fn_target_N"]): r for r in p121["records"]}
    sync = {s["label"]: s for s in p122["summaries"]}
    c = sync["C_revision"]
    p124min = p124["minimum_allowed_band_witness"]
    model_path = ROOT / "models" / "fra_model.xml"
    model_sha = hashlib.sha256(model_path.read_bytes()).hexdigest()

    checks = {
        "all_artifacts_present": not missing,
        "model_sha_match": model_sha == p120["model_sha256"] == "9ffc6e80b887cb579868b026e2b83414e2f9405ae7a171b3e5d6a8c0e5c24c1a",
        "P12_COMPLETE_true": acc["P12_COMPLETE"] is True,
        "certified_false": acc["certified"] is False,
        "px4_false": acc["PX4_NATIVE_BASELINE"] is False,
        "final_case_E": acc["FINAL_CASE"] == "E",
        "static_subcase_A": acc["STATIC_SUBCASE"] == "A",
        "mass_2p15": abs(p120["mass_audit"]["robot_mass_kg"] - 2.15) < 1e-9,
        "mu_0p5": abs(p120["wall_contact"]["sliding_mu"] - 0.5) < 1e-12,
        "timestamp_skew_confirmed": p120["summary_flags"]["P11_timestamp_skew_confirmed"] is True,
        "static_5N_found": static["5.0"]["status"] == "STATIC_EQUILIBRIUM_FOUND",
        "static_5N_residual_lt_1e_6": static["5.0"]["max_abs_generalized_residual_N_or_Nm"] < 1e-6,
        "static_8N_violation": static["8.0"]["status"] == "ANALYTICAL_CONSTRAINT_VIOLATION",
        "static_10N_violation": static["10.0"]["status"] == "ANALYTICAL_CONSTRAINT_VIOLATION",
        "static_12N_violation": static["12.0"]["status"] == "ANALYTICAL_CONSTRAINT_VIOLATION",
        "sync_C_has_161": c["hold_samples"] == 161,
        "sync_C_att_15_fraction_below_0p1": c["hold_att_leq_15_fraction"] < 0.1,
        "counterfactual_10N_15_only_12": next(
            r for r in p123["results"] if r["force_target_N"] == 10.0 and r["cap_deg"] == 15.0
        )["n_samples"] == 12,
        "counterfactual_10N_30_all_161": next(
            r for r in p123["results"] if r["force_target_N"] == 10.0 and r["cap_deg"] == 30.0
        )["n_samples"] == 161,
        "point_mass_8N_witness": p124min["force_N"] == 8.0
        and p124min["witness"]["status"] == "DYNAMIC_WITNESS_FOUND_SIMPLIFIED_POINT_MASS"
        and p124min["witness"]["within_0p05_m"] is True,
        "full_multibody_search_false": p124["full_multibody_search_performed"] is False,
        "strong_baseline_not_triggered": p125["triggered"] is False,
        "D_contact_aware_MPC_not_reproduced": p125["D_contact_aware_MPC"] == "NOT_REPRODUCED",
        "report_has_case_e": "Case E" in (REPORTS / "P12_REPORT.md").read_text(encoding="utf-8"),
        "sync_csv_rows_644": sum(1 for _ in csv.DictReader((REPORTS / "P12_2_SYNC.csv").open(encoding="utf-8"))) == 644,
        "counterfactual_csv_rows_15": sum(1 for _ in csv.DictReader((REPORTS / "P12_3_COUNTERFACTUAL.csv").open(encoding="utf-8"))) == 15,
        "static_csv_rows_4": sum(1 for _ in csv.DictReader((REPORTS / "P12_1_STATIC.csv").open(encoding="utf-8"))) == 4,
        "p12_sources_exist": all(
            (ROOT / "src" / n).exists()
            for n in ["p12_core.py", "p12_0_physical_audit.py", "p12_1_static.py",
                      "p12_2_sync.py", "p12_3_counterfactual.py", "p12_4_dynamic.py",
                      "p12_5_baseline_gate.py", "p12_6_decision.py"]
        ),
    }
    failed = [k for k, v in checks.items() if not v]
    payload = {
        "stage": "P12", "checks": checks, "failed": failed,
        "PASS": not failed,
        "artifact_count": len(REQUIRED),
        "note": "Files were read back with json.load/csv.DictReader; P11 files were not edited.",
    }
    (REPORTS / "P12_VALIDATION.json").write_text(json.dumps(payload, indent=2), encoding="utf-8")
    print(json.dumps(payload, indent=2))
    if failed:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
