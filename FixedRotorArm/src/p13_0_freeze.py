"""P13.0: freeze P12 evidence and correct its two semantic over-claims.

This does not alter Task G-v2.  It records hashes and re-labels P12.3/P12.4
so that P13 does not inherit a causal or full-multibody claim that P12 did not
establish.
"""
from __future__ import annotations

import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
REPORTS = ROOT / "reports"
MODEL = ROOT / "models" / "fra_model.xml"

HASHED = [
    "P12_STAGE_ACCEPTANCE.json",
    "P12_1_STATIC.json",
    "P12_2_SYNC.json",
    "P12_3_COUNTERFACTUAL.json",
    "P12_4_DYNAMIC.json",
    "P12_5_BASELINE_GATE.json",
    "P12_REPORT.md",
    "P11_4_TASK_G_V2.json",
]


def sha(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def main() -> None:
    acc = json.loads((REPORTS / "P12_STAGE_ACCEPTANCE.json").read_text(encoding="utf-8"))
    p121 = json.loads((REPORTS / "P12_1_STATIC.json").read_text(encoding="utf-8"))
    p123 = json.loads((REPORTS / "P12_3_COUNTERFACTUAL.json").read_text(encoding="utf-8"))
    p124 = json.loads((REPORTS / "P12_4_DYNAMIC.json").read_text(encoding="utf-8"))
    p125 = json.loads((REPORTS / "P12_5_BASELINE_GATE.json").read_text(encoding="utf-8"))
    p11 = json.loads((REPORTS / "P11_4_TASK_G_V2.json").read_text(encoding="utf-8"))

    static_status = {str(r["fn_target_N"]): r["status"] for r in p121["records"]}
    payload = {
        "stage": "P13.0",
        "certified": False,
        "px4_native_baseline": False,
        "P12_COMPLETE": bool(acc["P12_COMPLETE"]),
        "P12_CERTIFIED": bool(acc["certified"]),
        "STATIC_CASE": "ANALYTICAL_CONSTRAINT_VIOLATION",
        "STATIC_CASE_SCOPE": (
            "P12 stated assumptions only: single vertical wall, static, no other external force, "
            "Coulomb friction mu=0.5, thrust axis <=15 deg.  It covers the 8/10/12 N targets, "
            "not the full 8-12 N band and not the dynamic task."
        ),
        "STATIC_STATUS_BY_FORCE": static_status,
        "FULL_TASK_G_V2": "UNRESOLVED",
        "FULL_TASK_G_V2_P12_CASE": acc["FINAL_CASE"],
        "PX4_NATIVE_BASELINE": False,
        "P12_5_TRIGGERED": bool(p125["triggered"]),
        "P12_4_DYNAMIC_STATUS": p124["full_task_g_v2_dynamic_status"],
        "revisions": {
            "P12.3": {
                "old_claim": "counterfactual attitude-cap experiment",
                "corrected_status": "POST_HOC_ADMISSIBILITY_FILTER_ON_THE_SAME_TRAJECTORY",
                "reason": (
                    "The cap was applied to samples of one already-run trajectory; it did not "
                    "re-run the controller with a different attitude constraint.  Therefore it "
                    "does not identify a causal effect of 'more allowed horizontal thrust'."
                ),
                "labels": p123["cap_interpretation"],
            },
            "P12.4": {
                "old_claim": "8 N dynamic witness",
                "corrected_status": "RELAXED_POINT_MASS_CANDIDATE",
                "reason": (
                    "The 8 N construction is a point-mass vertical channel with a favorable "
                    "friction assumption (friction fully downward).  It has no arm kinematics, "
                    "contact point wall constraint, joint torque, attitude moment, retreat or "
                    "full 4.2 s replay."
                ),
                "point_mass_status": p124["minimum_allowed_band_witness"]["witness"]["status"],
                "point_mass_scope": p124["minimum_allowed_band_witness"]["witness"]["scope"],
                "full_multibody_search_performed": p124.get("full_multibody_search_performed", False),
            },
        },
        "task_g_v2_frozen": {
            "contact_target_m": p11["task_definition"]["contact_target_m"],
            "force_target_N": p11["task_definition"]["force_target_N"],
            "force_tol_N": p11["task_definition"]["force_tol_N"],
            "hold_window_s": p11["task_definition"]["hold_window_s"],
            "base_target_m": p11["task_definition"]["base_target_m"],
            "base_position_tol_m": p11["task_definition"]["base_position_tol_m"],
            "base_attitude_tol_deg": p11["task_definition"]["base_attitude_tol_deg"],
            "deadline_s": p11["task_definition"]["deadline_s"],
            "retreat_target_m": p11["task_definition"]["retreat_target_m"],
            "retreat_target_tol_m": p11["task_definition"]["retreat_target_tol_m"],
            "retreat_normal_clearance_min_m": p11["task_definition"]["retreat_normal_clearance_min_m"],
            "no_contact_hold_s": p11["task_definition"]["no_contact_hold_s"],
            "model_sha256": p11["task_definition"]["model_sha256"],
        },
        "hashes": {n: sha(REPORTS / n) for n in HASHED},
        "model_sha256": sha(MODEL),
        "model_sha_matches_task": sha(MODEL) == p11["task_definition"]["model_sha256"],
        "P11_FILES_EDITED": False,
        "TASK_G_V2_EDITED": False,
    }
    (REPORTS / "P13_0_FREEZE.json").write_text(json.dumps(payload, indent=2), encoding="utf-8")
    (REPORTS / "P13_0_FREEZE.md").write_text(f"""# P13.0 冻结 P12 证据

- P12 静态结论：`{payload['STATIC_CASE']}`，仅限 P12 声明的单墙/静态/15°/μ=0.5/8-10-12 N 目标。
- 完整 Task G-v2：`UNRESOLVED`；P12.5 未触发；`certified=false`，`PX4_NATIVE_BASELINE=false`。
- P12.3 已改称 `POST_HOC_ADMISSIBILITY_FILTER_ON_THE_SAME_TRAJECTORY`：不是重跑控制器的因果反事实。
- P12.4 已改称 `RELAXED_POINT_MASS_CANDIDATE`：不是完整多体 `DYNAMIC_WITNESS_FOUND`。
- 模型 SHA：`{payload['model_sha256']}`；与 Task G-v2 记录一致：`{payload['model_sha_matches_task']}`。
- P11 与 Task G-v2 均未编辑。
""", encoding="utf-8")
    print(json.dumps({"model_sha_match": payload["model_sha_matches_task"],
                      "static_status": static_status}, indent=2))


if __name__ == "__main__":
    main()
