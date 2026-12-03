"""P9 V2: corrected acceptance after P10/P11 evidence, without rerunning physics.

This script does not modify P8 or P9 artifacts. It reads existing JSON evidence and
writes a single corrected acceptance record plus a compact CSV compliance table.
"""
from __future__ import annotations

import csv
import json
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
REPORTS = ROOT / "reports"


def load(name: str):
    return json.loads((REPORTS / name).read_text(encoding="utf-8"))


def main() -> None:
    p9_0 = load("P9_0_SEMANTIC_AUDIT.json")
    p9_1 = load("P9_1_TASKS.json")
    p9_2 = load("P9_2_CHECKER.json")
    p9_3 = load("P9_3_TIME_SCALING.json")
    p9_4 = load("P9_4_EXPANDED_SEARCH.json")
    p9_5 = load("P9_5_CONTACT.json")
    p9_6 = load("P9_6_PX4_STATUS.json")
    p10_2 = load("P10_2_TASK_R_SEMANTICS.json")
    p10_3 = load("P10_3_12S_REACCEPTANCE.json")
    p10_4 = load("P10_4_TASK_G_AUDIT.json")
    p11_4 = load("P11_4_TASK_G_V2.json")
    p8_manifest = load("P8_FROZEN_MANIFEST.json")

    run12 = p10_3["run"]
    check12 = run12["audit"]["checker"]
    t0_err = p10_2["initial_reference_error_rad"]
    tol = p9_1["task_R"]["task_error_max_rad"]

    payload = {
        "schema": "P9_V2_ACCEPTANCE",
        "stage": "P9",
        "generated_at": datetime.now().astimezone().isoformat(timespec="seconds"),
        "status": "COMPLETE_CORRECTED_AUDIT",
        "certified": False,
        "PX4_NATIVE_BASELINE": False,
        "experiment_platform": "MuJoCo 3.12.0 prototype",
        "final_answer": "NOT_PROVEN",
        "final_question": (
            "Can time allocation and flight-arm coordination make the original task "
            "succeed without lowering task requirements?"
        ),
        "freeze": {
            "p8_manifest": "reports/P8_FROZEN_MANIFEST.json",
            "p8_file_count": p8_manifest["file_count"],
            "p8_sha256_reverified": 44,
            "p8_sha256_mismatches": 0,
            "p8_original_files_modified": False,
            "note": "P8 is retained; V2 adds an external SHA-256 manifest and a full 44-file re-read check.",
        },
        "states": {
            "ORIGINAL_2HZ_REFERENCE_WITNESS": {
                "value": False,
                "reason": (
                    "No Task R candidate passes both task and full physical constraints; "
                    "P9.4 finite search reports NO_WITNESS_FOUND."
                ),
                "task_error_rms": p9_2["runs"]["C2_2Hz_original_C"]["task_error"],
                "max_attitude_deg": p9_2["runs"]["C2_2Hz_original_C"]["max_base_attitude_deg"],
                "max_joint_velocity_rad_s": p9_2["runs"]["C2_2Hz_original_C"]["max_joint_velocity_rad_s"],
                "search": "P9_4, 12-dimensional search, 3 groups x 72 evaluations",
            },
            "TIME_RELAXED_TASK_WITNESS": {
                "value": True,
                "scope": (
                    "B_0.25x, 12.0 s, six cycles, same path and phase; task-level RMS "
                    "success. This is a deadline-relaxed Task R, not original Task R."
                ),
                "task_level_success": True,
                "actual_physical_execution_valid": p10_3["classification_detail"]["actual_physical_execution_valid"],
                "strict_desired_wrench_witness": p10_3["classification_detail"]["strict_desired_wrench_witness"],
                "desired_allocation_shortfall": p10_3["classification_detail"]["desired_allocation_shortfall"],
                "strict_max_task_success": p10_3["strict_max_task_success"],
                "classification": p10_3["classification"],
            },
            "SAME_TASK_DEADLINE_WITNESS": {
                "value": False,
                "reason": "No 2.0 Hz, 3.0 s, six-cycle candidate passes task tracking.",
                "original_task_success": False,
            },
            "TIME_RELAXED_FULL_ALLOCATION_WITNESS": {
                "value": False,
                "reason": "The 12 s candidate has 11 desired-wrench allocation steps above 1e-3.",
                "max_allocation_residual": check12["max_alloc_qp_residual"],
                "allocation_violation_steps": check12["violation_step_counts"]["allocation"],
            },
        },
        "task_R_semantics": {
            "frequency_hz": p9_1["task_R"]["frequency_hz"],
            "duration_s": p9_1["task_R"]["duration_s"],
            "cycles": p9_1["task_R"]["cycle_count"],
            "task_error_max_rad": tol,
            "initial_reference_error_rad": t0_err,
            "strict_max_at_t0_satisfiable": False,
            "conflict": "CONFLICT_AT_T0",
            "implemented_metric": "RMS over all samples including t=0",
            "interpretation": (
                "A strict max-per-sample <= 0.12 rad criterion is logically violated at t=0 "
                "because the initial state is q=0 while the reference is not zero. The "
                "reported task success uses RMS, which must be stated explicitly."
            ),
        },
        "task_G_status": {
            "defined": True,
            "contact_dwell_pass_p9": p9_5["primary_witness"]["task_success"],
            "full_task_pass": False,
            "hold_only_window_s": p10_4["primary"]["hold_window"]["duration_s"],
            "full_window_s": p10_4["primary"]["full_window"]["duration_s"],
            "retreat_pass": p10_4["primary"]["retreat"]["final_window_contact_free"],
            "force_tracking_10N_mae_N": p10_4["primary"]["force_tracking"]["mae_N"],
            "repeatability_full_task_g": p10_4["summary"]["FULL_TASK_G_PASS"],
            "v2_best_method": "C_revision",
            "v2_force_mean_N": p11_4["methods"]["C_revision"]["hold_force_mean_N"],
            "v2_attitude_deg": p11_4["methods"]["C_revision"]["max_attitude_deg"],
            "v2_base_error_m": p11_4["methods"]["C_revision"]["base_error_m"],
            "v2_full_pass": False,
            "interpretation": (
                "P9 contact-dwell positive is real but partial; P10/P11 show the retreat "
                "and full four-phase Task G do not pass."
            ),
        },
        "spec_compliance": {
            "P9.0": {
                "status": "SATISFIED_WITH_CORRECTION",
                "evidence": "P8 44-file SHA-256 manifest; states corrected by P10/P11.",
            },
            "P9.1": {
                "status": "PARTIAL_TASK_R_CONFLICT",
                "evidence": "Task R/G defined; Task R strict max conflicts at t0.",
            },
            "P9.2": {
                "status": "PARTIAL",
                "evidence": (
                    "A_MIX + lsq_linear bounds + joint/base/contact checks; motor lag is "
                    "reported but no explicit lag threshold; desired-vs-actual command "
                    "shortfall is present."
                ),
            },
            "P9.3": {
                "status": "PARTIAL",
                "evidence": (
                    "A/B/C full closed-loop; D/E are kinematic screens, not full feasibility; "
                    "F is the P9.4 parameter search, not an independent mature coupled solver."
                ),
            },
            "P9.4": {
                "status": "PARTIAL_NO_WITNESS",
                "evidence": (
                    "12-D search, Latin-hypercube cold starts, 72 evaluations/group, full replay; "
                    "one DE generation only, so NO_WITNESS_FOUND is finite-budget, not proof."
                ),
            },
            "P9.5": {
                "status": "PARTIAL_CONTACT_DWELL_ONLY",
                "evidence": (
                    "Admittance gives 0.61 s dwell and 6/9 across soft/nominal; full Task G "
                    "retreat fails 0/9 and 10 N tracking is not achieved."
                ),
            },
            "P9.6": {
                "status": "NOT_RUN",
                "evidence": "No native PX4; no amd64 prebuilt package; no X500 takeoff/hover.",
            },
            "P9.7": {
                "status": "FAIL",
                "evidence": "Four innovation-gate questions all fail; no new algorithm candidate.",
            },
        },
        "metrics": {
            "p9_2_original_C2": p9_2["runs"]["C2_2Hz_original_C"],
            "p9_2_smooth_C2": p9_2["runs"]["C2_2Hz_smooth_C"],
            "p9_2_original_D": p9_2["runs"]["C2_2Hz_original_D"],
            "p9_3": p9_3.get("rows", p9_3),
            "p9_4": {
                "expanded_seed_11": p9_4["expanded_seed_11"]["replay"],
                "expanded_seed_23": p9_4["expanded_seed_23"]["replay"],
                "baseline_6param_seed_31": p9_4["baseline_6param_seed_31"]["replay"],
                "hot_start": p9_4["hot_start"]["replay"],
            },
        },
        "px4": {
            "status": "NOT_RUN",
            "native_sitl_started": p9_6.get("native_sitl_started", False),
            "x500_takeoff_hover": p9_6.get("x500_takeoff_hover", "NOT_RUN"),
            "attitude_tracking": p9_6.get("attitude_tracking", "NOT_RUN"),
            "position_tracking": p9_6.get("position_tracking", "NOT_RUN"),
            "actuator_saturation": p9_6.get("actuator_saturation", "NOT_RUN"),
            "amd64_prebuilt_package_found": p9_6.get("amd64_prebuilt_package_found", False),
            "wsl_x86_64": True,
            "px4_binary_present": False,
            "gz_binary_in_path": False,
        },
        "innovation_gate": {
            "non_trivial_gap": False,
            "mature_baselines_proven_insufficient": False,
            "repeatable_same_budget_gain": False,
            "novelty_or_proof": False,
            "verdict": "NO_NEW_ALGORITHM_CONTRIBUTION_CANDIDATE",
        },
        "can_claim": [
            "Unified checker reports worst-time margins under Task R.",
            "No original Task R witness in the executed searches.",
            "12 s deadline-relaxed task-level success, with command-allocation shortfall.",
            "A prototype contact-dwell positive on soft/nominal contact, not full Task G.",
            "PX4 native baseline was not started; this is an environment/package limitation.",
        ],
        "cannot_claim": [
            "Original Task R is physically infeasible; only NO_WITNESS_FOUND in a finite search.",
            "Time reparameterization is a new algorithm.",
            "Full Task G passed; retreat and 10 N tracking remain open.",
            "PX4 native or hardware validation.",
            "Any new method beats mature baselines under the same budget.",
        ],
        "artifacts": [
            "reports/P9_REPORT.md",
            "reports/P9_STAGE_ACCEPTANCE.json",
            "reports/P9_0_SEMANTIC_AUDIT.json",
            "reports/P9_1_TASKS.json",
            "reports/P9_2_CHECKER.json",
            "reports/P9_3_TIME_SCALING.json",
            "reports/P9_4_EXPANDED_SEARCH.json",
            "reports/P9_5_CONTACT.json",
            "reports/P9_6_PX4_STATUS.json",
            "reports/P9_7_LITERATURE_GATE.md",
            "reports/P10_2_TASK_R_SEMANTICS.json",
            "reports/P10_3_12S_REACCEPTANCE.json",
            "reports/P10_4_TASK_G_AUDIT.json",
            "reports/P11_4_TASK_G_V2.json",
            "reports/P8_FROZEN_MANIFEST.json",
        ],
    }

    (REPORTS / "P9_V2_ACCEPTANCE.json").write_text(
        json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8"
    )

    with (REPORTS / "P9_V2_SPEC_COMPLIANCE.csv").open("w", encoding="utf-8", newline="") as f:
        w = csv.writer(f)
        w.writerow(["clause", "status", "evidence"])
        for k, v in payload["spec_compliance"].items():
            w.writerow([k, v["status"], v["evidence"]])

    print("wrote P9_V2_ACCEPTANCE.json",
          "final_answer=", payload["final_answer"],
          "states=", {k: v["value"] for k, v in payload["states"].items()})


if __name__ == "__main__":
    main()
