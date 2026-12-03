"""P12.5: strong-baseline gate.

No independent contact-aware NMPC/INDI or whole-body QP is implemented unless
P12.1/P12.4 establish a reasonable full-multibody dynamic space.  The only
dynamic construction in P12.4 is a point-mass vertical-channel witness, not a
full Task G-v2 witness.  D_hybrid is not an advanced baseline.
"""
from __future__ import annotations

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
REPORTS = ROOT / "reports"
REPORTS.mkdir(parents=True, exist_ok=True)


def main() -> None:
    p121 = json.loads((REPORTS / "P12_1_STATIC.json").read_text(encoding="utf-8"))
    p124 = json.loads((REPORTS / "P12_4_DYNAMIC.json").read_text(encoding="utf-8"))
    static_status = {str(r["fn_target_N"]): r["status"] for r in p121["records"]}
    payload = {
        "stage": "P12.5", "certified": False, "px4_native_baseline": False,
        "gate": "only if a reasonable full-multibody dynamic space is established",
        "triggered": False,
        "trigger_status": "NOT_TRIGGERED_NO_FULL_DYNAMIC_WITNESS",
        "static_status_by_force": static_status,
        "dynamic_status": p124["full_task_g_v2_dynamic_status"],
        "point_mass_only_witness": p124["minimum_allowed_band_witness"],
        "candidate_baselines": [
            {"name": "contact-aware NMPC + whole-body INDI", "status": "NOT_IMPLEMENTED"},
            {"name": "whole-body QP with explicit underactuation and actuator constraints", "status": "NOT_IMPLEMENTED"},
            {"name": "existing hybrid position-force baseline D_hybrid", "status": "NOT_AN_ADVANCED_BASELINE"},
        ],
        "reason": (
            "P12.1 gives a static 5 N equilibrium and analytic static incompatibility at "
            "8/10/12 N under 15 deg. P12.4 finds only an 8 N point-mass vertical-channel "
            "construction; it has no arm/attitude moment, contact geometry, retreat or 4.2 s "
            "evidence. P12.2/P12.3 show the existing C/D trajectories still breach 15 deg. "
            "Therefore there is no full Task G-v2 dynamic witness to justify implementing a "
            "new strong controller and comparing it as if it solved a demonstrated task."
        ),
        "D_contact_aware_MPC": "NOT_REPRODUCED",
        "D_hybrid_disclaimer": (
            "D_hybrid is a force-distribution variant of the shared admittance/position core; "
            "it is not a contact-aware MPC, INDI or whole-body QP."
        ),
        "next_only_if": [
            "a full MuJoCo 4.2 s witness satisfies 15 deg, 8-12 N, 0.05 m base, retreat and no-contact constraints",
            "or an explicit independent task version supplies the otherwise unspecified velocity bounds",
        ],
    }
    (REPORTS / "P12_5_BASELINE_GATE.json").write_text(json.dumps(payload, indent=2), encoding="utf-8")
    print(json.dumps({"triggered": False, "static": static_status}, indent=2))


if __name__ == "__main__":
    main()
