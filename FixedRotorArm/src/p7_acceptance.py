"""Create the P7 stage acceptance summary from the evidence JSON files."""
from __future__ import annotations

import json
from pathlib import Path

OUT = Path(__file__).resolve().parents[1] / "reports"


def load(name: str) -> dict:
    return json.loads((OUT / name).read_text(encoding="utf-8"))


def main() -> None:
    p70 = load("P7_0_AUDIT.json")
    p71 = load("P7_REFERENCE_REALIZABILITY.json")
    p72 = load("P7_NUMERICAL_ATTRIBUTION.json")
    p73 = load("P7_COMPENSATION_ABLATION.json")
    p74 = load("P7_FEASIBILITY_EVIDENCE.json")
    p75 = load("P7_CONTACT_SEPARATION.json")
    p76 = load("P7_SCIENTIFIC_DECISION.json")

    count_71 = {
        "conditions": len(p71["conditions"]),
        "necessary_violation": sum(1 for c in p71["conditions"] if not c["necessary_conditions_ok"]),
        "task_success_runs": sum(1 for c in p71["conditions"] for a in c["actual"] if a["task_success"]),
        "total_actual_runs": sum(len(c["actual"]) for c in p71["conditions"]),
    }
    count_72 = {
        "cases": len(p72["cases"]),
        "runs": sum(len(c["runs"]) for c in p72["cases"]),
        "dt_levels": [0.0025, 0.00125, 0.000625, 0.0003125],
    }
    c2_ablation = None
    for case in p73["cases"]:
        if case["case"]["id"] == "C_055kg_2p0Hz":
            c2_ablation = {
                r["config"]["id"]: {
                    "max_base_error_m": r["max_base_pos_error_m"],
                    "task_success": r["task_success"],
                    "max_ff_norm_N": r["max_ff_norm_N"],
                    "max_ff_norm_Nm": r["max_ff_norm_Nm"],
                    "ff_clip_fraction": r["ff_clip_fraction"],
                    "max_alloc_residual": r["max_alloc_residual"],
                }
                for r in case["runs"]
            }
    states_74 = {c["condition_id"]: c["state"] for c in p74["conditions"]}
    summary = {
        "stage": "P7",
        "status": "EVIDENCE_COMPLETE_NO_ALGORITHM_AUTHORIZATION",
        "certified": False,
        "PX4_NATIVE_BASELINE": False,
        "new_controller_added": False,
        "innovation_claimed": False,
        "P6_history_modified": False,
        "p7_0": {
            "signed_order_sequence": p70["observed_order_sequence"],
            "signed_order_min": p70["observed_order_min"],
            "signed_order_max": p70["observed_order_max"],
            "gate3_split": p70["gate3_split"],
        },
        "p7_1": {"counts": count_71, "conditions": [
            {
                "condition_id": c["condition_id"],
                "necessary_conditions_ok": c["necessary_conditions_ok"],
                "reference_violation_reasons": c["reference_violation_reasons"],
                "inverse": c["inverse"],
                "actual": c["actual"],
            } for c in p71["conditions"]
        ]},
        "p7_2": {"counts": count_72, "comparisons": p72["comparisons"]},
        "p7_3": {"case_C2": c2_ablation, "flight_gains_identical": True},
        "p7_4": {"states": states_74, "witness_search": p74["witness_search"],
                 "replay": p74["replay"]},
        "p7_5": {"counts": p75["counts"], "safety_threshold_N": 30.0,
                 "effective_force_N": 5.0, "effective_duration_s": 0.20},
        "p7_6": {
            "criteria": p76["criteria"],
            "all_four_met": p76["all_four_met"],
            "new_algorithm_design_authorized": p76["new_algorithm_design_authorized"],
            "exploratory_development_allowed": p76["exploratory_development_allowed"],
            "decision": p76["decision"],
            "next_stage_acceptance_criteria": p76["next_stage_acceptance_criteria"],
        },
        "deliverables": [
            "reports/P7_REPORT.md",
            "reports/P7_0_AUDIT.json",
            "reports/P7_REFERENCE_REALIZABILITY.json",
            "reports/P7_NUMERICAL_ATTRIBUTION.json",
            "reports/P7_COMPENSATION_ABLATION.json",
            "reports/P7_FEASIBILITY_EVIDENCE.json",
            "reports/P7_CONTACT_SEPARATION.json",
            "reports/P7_SCIENTIFIC_DECISION.json",
        ],
    }
    (OUT / "P7_STAGE_ACCEPTANCE.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    print("written")


if __name__ == "__main__":
    main()
