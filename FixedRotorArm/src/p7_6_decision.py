"""P7.6: decide whether a new algorithm is authorized by the evidence."""
from __future__ import annotations

import json
from pathlib import Path

OUT = Path(__file__).resolve().parents[1] / "reports"


def main() -> None:
    p70 = json.loads((OUT / "P7_0_AUDIT.json").read_text(encoding="utf-8"))
    p71 = json.loads((OUT / "P7_REFERENCE_REALIZABILITY.json").read_text(encoding="utf-8"))
    p72 = json.loads((OUT / "P7_NUMERICAL_ATTRIBUTION.json").read_text(encoding="utf-8"))
    p73 = json.loads((OUT / "P7_COMPENSATION_ABLATION.json").read_text(encoding="utf-8"))
    p74 = json.loads((OUT / "P7_FEASIBILITY_EVIDENCE.json").read_text(encoding="utf-8"))
    p75 = json.loads((OUT / "P7_CONTACT_SEPARATION.json").read_text(encoding="utf-8"))

    # Conservative criteria.
    repeated_failure = bool(p70["gate3_split"]["phenomenon_reproducibility"]["status"] == "PARTIAL")
    implementation_excluded = bool(p74["replay"]["replay_consistent"])
    dt_attribution_available = bool(p72["comparisons"])
    feasibility_evidence = bool(any(s["state"] == "FEASIBLE_WITNESS_FOUND" for s in p74["conditions"]))
    mature_baseline_available = False  # no PX4 native SITL baseline yet
    specific_limitation_stated = True
    criteria = {
        "repeatable_failure_without_obvious_implementation_error": {
            "value": bool(repeated_failure and implementation_excluded),
            "basis": "P6 reproducibility + P7.4 independent replay; replay is exact only if replay_consistent=true.",
        },
        "reasonable_feasibility_evidence_or_clear_verifiable_question": {
            "value": feasibility_evidence,
            "basis": "C1 empirical witness; C2 no witness; C3/C4/C5 necessary-limit violations. This is not a full oracle.",
        },
        "mature_control_planning_baseline_still_has_measurable_gap": {
            "value": mature_baseline_available,
            "basis": "PX4/Gazebo native baseline is not established; no mature controller/planner comparison under identical conditions.",
        },
        "specific_information_planning_or_control_limit_identified": {
            "value": specific_limitation_stated,
            "basis": "P7.1 saturations/initial reference mismatch, P7.2 event chain, P7.3 feedforward path, P7.5 contact separation.",
        },
    }
    all_four = all(bool(v["value"]) for v in criteria.values())
    out = {
        "stage": "P7.6_scientific_route_decision",
        "criteria": criteria,
        "all_four_met": all_four,
        "new_algorithm_design_authorized": all_four,
        "exploratory_development_allowed": True,
        "performance_or_theory_claim_allowed": False,
        "decision": (
            "Do not design or claim a new algorithm yet. The evidence supports an exploratory mechanism study only; "
            "the mature-baseline criterion is missing and feasibility is only partially separated."
        ),
        "revised_scientific_question": (
            "Which boundary reference trajectories violate actuator/joint necessary limits, which failures are numerical "
            "or implementation artifacts, and which remaining failures are attributable to the coupled flight-arm control "
            "under a mature PX4-native baseline?"
        ),
        "next_stage_acceptance_criteria": [
            "PX4/Gazebo native SITL builds and runs; a native hover + no-wall + wall-contact baseline is recorded with the same task definitions.",
            "Every P7.1 boundary condition has a necessary-condition audit and an explicit state; no REFERENCE_CONSTRAINT_VIOLATION is confused with general infeasibility.",
            "P7.2 time-step halving is repeated for every failure case used in the scientific claim; the first-event chain and replay error are reported.",
            "P7.3 ablation keeps flight gains fixed and reports the 0.5 N/0.5 Nm clamp activity; no gain retuning is credited to B/C.",
            "P7.4 has either a feasible witness for a non-C1 boundary condition or a strictly derived PROVEN_INFEASIBLE_UNDER_ASSUMPTIONS; otherwise no new algorithm.",
            "P7.5 keeps the 30 N safety threshold separate from the >=5 N and >=0.20 s effective-operation criterion; a low-force contact is not called a completed operation.",
            "A new algorithm is authorized only after a mature PX4-native baseline succeeds under the same condition where the frozen baseline has a measurable, repeatable gap.",
        ],
        "contact_and_safety": {
            "safety_threshold_N": 30.0,
            "effective_operation_threshold_N": 5.0,
            "effective_operation_duration_s": 0.20,
            "counts": p75["counts"],
        },
        "certified": False,
        "PX4_NATIVE_BASELINE": False,
        "new_controller_added": False,
        "innovation_claimed": False,
    }
    (OUT / "P7_SCIENTIFIC_DECISION.json").write_text(json.dumps(out, ensure_ascii=False, indent=2), encoding="utf-8")
    print("all_four", all_four, "replay", implementation_excluded)
    print("written")


if __name__ == "__main__":
    main()
