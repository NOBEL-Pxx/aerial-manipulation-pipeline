"""P14.5: final decision and stop.  One of A/B/C/D must be selected."""
from __future__ import annotations

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
REPORTS = ROOT / "reports"

p140 = json.loads((REPORTS / "P14_0_AUDIT.json").read_text(encoding="utf-8"))
p141 = json.loads((REPORTS / "P14_1_COM.json").read_text(encoding="utf-8"))
p142 = json.loads((REPORTS / "P14_2_BOUND.json").read_text(encoding="utf-8"))
p143 = json.loads((REPORTS / "P14_3_RECOVERY.json").read_text(encoding="utf-8"))
p144 = json.loads((REPORTS / "P14_4_BASELINE.json").read_text(encoding="utf-8"))

threshold = 0.04432
outer = float(p141["psi_outer_interval"]["total_width_m"])
final = {
    "stage": "P14.5",
    "certified": False,
    "px4_native_baseline": False,
    "FINAL_VERDICT": "C_BOUND_INCONCLUSIVE",
    "A_SOUND_NECESSARY_CONDITION_EXCLUSION": False,
    "B_FULL_DYNAMIC_WITNESS_FOUND": False,
    "C_BOUND_INCONCLUSIVE": True,
    "D_MODEL_OR_CERTIFICATE_ERROR": False,
    "D_COMPONENT_P13_ARTIFACT_ERRORS": True,
    "P14_CERTIFICATE_SOUND": True,
    "FULL_TASK_G_V2": "UNRESOLVED",
    "FULL_DYNAMIC_WITNESS_FOUND": False,
    "NO_WITNESS_FOUND": True,
    "NO_WITNESS_SCOPE": "P13.4 six-candidate diagnostic replay and the original 14-row exploratory replay; not a global proof",
    "SOUND_NECESSARY_CONDITION_ESTABLISHED": True,
    "SOUND_EXCLUSION_ESTABLISHED": False,
    "OUTER_PSI_RANGE_M": outer,
    "REQUIRED_PSI_RANGE_M": threshold,
    "OUTER_RANGE_EXCEEDS_REQUIRED": bool(outer > threshold),
    "STOP_RULE_TRIGGERED": True,
    "REASON_FOR_C": (
        "The contact-force necessary condition is valid and independently re-derived, "
        "but its outer reachable-psi interval is 1.0276 m, far above the required 0.04432 m. "
        "A superset wider than the requirement cannot exclude the task.  No full witness was found."
    ),
    "P13_ARTIFACT_DEFECTS": {
        "P13_1_sampling_mismatch": True,
        "P13_1_valid_integral_m": p140["sampling_audit"]["C_revision"]["gap_integral_valid_only"],
        "P13_1_all_integral_m": p140["sampling_audit"]["C_revision"]["gap_integral_all"],
        "P13_4_coulomb_cone_magnitude_only": True,
        "P13_4_safety_normal_not_total": True,
        "P13_omega_world_frame_mislabeled": True,
        "effect_on_final_C": "The defects are confined to P13 certificates and observables; P14 corrects the sampling, the COM map, and the omega frame. They do not make the P14 bound false.",
    },
    "P14_4_BASELINE": p144["status"],
    "P14_4_SIM_EVALUATIONS": p144["budget"]["simulation_evaluations"],
    "P13_EVIDENCE_PRESERVED": True,
    "MODEL_SHA256": p140["model_sha256"],
    "ARTIFACTS": [
        "reports/P14_0_AUDIT.json",
        "reports/P14_0_AUDIT.md",
        "reports/P14_1_COM.json",
        "reports/P14_1_COM.md",
        "reports/P14_2_BOUND.json",
        "reports/P14_2_BOUND.md",
        "reports/P14_3_RECOVERY.json",
        "reports/P14_3_RECOVERY.md",
        "reports/P14_4_BASELINE.json",
        "reports/P14_4_BASELINE.md",
        "reports/P14_REPORT.md",
        "reports/P14_STAGE_ACCEPTANCE.json",
        "reports/P14_VALIDATION.json",
    ],
    "STANDARD_VS_NEW": {
        "standard_rigid_body_kinematics": "p_COM = p_base + R_base rho(q) and the COM velocity transport are textbook rigid-body kinematics; no new method claimed.",
        "standard_contact_force_bound": "The psi acceleration bound is a standard Newton-Euler / friction-cone necessary condition, not an original controller or algorithm.",
        "new_in_P14": "Only the audit/certificate: the corrected sampling comparison, the explicit outer-interval superset proof, and the exact COM map verification. No new controller or optimizer is claimed.",
    },
    "LIMITATIONS": [
        "The outer interval uses the full arm-offset ball and the base ±0.05 box; it is conservative by design. Its width exceeding 0.04432 m is enough to prevent exclusion, but it does not prove reachability of any psi value.",
        "If the base tolerance is terminal-only, the window-wide bound is not required; the true window reachable set can be larger, so the C conclusion is unchanged.",
        "The 0.4 s window is assumed continuous and within 8-12 N; no full-system certificate is claimed.",
        "P13.4's candidate replay remains exploratory and its gate was not formally satisfied.",
        "No mature baseline was run; absence of a witness is bounded, not global.",
    ],
}
(REPORTS / "P14_5_DECISION.json").write_text(json.dumps(final, indent=2), encoding="utf-8")
print(json.dumps({k: final[k] for k in (
    "FINAL_VERDICT", "A_SOUND_NECESSARY_CONDITION_EXCLUSION",
    "B_FULL_DYNAMIC_WITNESS_FOUND", "C_BOUND_INCONCLUSIVE",
    "OUTER_PSI_RANGE_M", "REQUIRED_PSI_RANGE_M", "STOP_RULE_TRIGGERED",
)}, indent=2))
