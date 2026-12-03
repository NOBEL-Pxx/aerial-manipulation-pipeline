"""P13 validation: read back every P13 artifact and verify internal consistency."""
from __future__ import annotations

import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
REPORTS = ROOT / "reports"
MODEL = ROOT / "models" / "fra_model.xml"


def sha(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def main() -> None:
    required = [
        "P13_0_FREEZE.json", "P13_0_FREEZE.md",
        "P13_1_DIRECTIONAL.json", "P13_1_DIRECTIONAL.md",
        "P13_2_CONTACT_CONSISTENCY.json", "P13_2_CONTACT_CONSISTENCY.md",
        "P13_3_TASK_BOUNDS.json", "P13_3_TASK_BOUNDS.md",
        "P13_4_FULL_SEARCH.json", "P13_4_FULL_SEARCH.md",
        "P13_5_RECOVERY.json", "P13_5_RECOVERY.md",
        "P13_6_DECISION.json", "P13_REPORT.md", "P13_STAGE_ACCEPTANCE.json",
    ]
    missing = [n for n in required if not (REPORTS / n).is_file()]
    parsed = {}
    json_errors = {}
    for n in required:
        if not n.endswith(".json"):
            continue
        try:
            parsed[n] = json.loads((REPORTS / n).read_text(encoding="utf-8"))
        except Exception as exc:  # noqa: BLE001
            json_errors[n] = repr(exc)

    p130 = parsed.get("P13_0_FREEZE.json", {})
    p131 = parsed.get("P13_1_DIRECTIONAL.json", {})
    p132 = parsed.get("P13_2_CONTACT_CONSISTENCY.json", {})
    p133 = parsed.get("P13_3_TASK_BOUNDS.json", {})
    p134 = parsed.get("P13_4_FULL_SEARCH.json", {})
    p135 = parsed.get("P13_5_RECOVERY.json", {})
    acc = parsed.get("P13_STAGE_ACCEPTANCE.json", {})

    frozen_hash_mismatch = []
    for n, expected in p130.get("hashes", {}).items():
        current = sha((REPORTS / n).parent / n) if (REPORTS / n).is_file() else None
        if current != expected:
            frozen_hash_mismatch.append({"file": n, "expected": expected, "current": current})

    checks = {
        "required_files_present": not missing,
        "json_parse_ok": not json_errors,
        "model_sha_matches_task": p130.get("model_sha_matches_task", False),
        "p12_and_p11_hashes_unchanged": not frozen_hash_mismatch,
        "p131_c_revision_has_negative_integral": p131.get("methods", {}).get("C_revision", {}).get("integral_gap", 0) < 0,
        "p132_status_relaxed": p132.get("status") == "RELAXED_POINT_MASS_TRAJECTORY",
        "p133_constant_10_violation": p133.get("constant_10N", {}).get("status") == "NECESSARY_CONDITION_VIOLATION_POINT_MASS",
        "p134_no_witness": p134.get("witness", {}).get("found") is False,
        "p134_rows_14": len(p134.get("rows", [])) == 14,
        "p135_no_safe_recovery": p135.get("summary", {}).get("safe_recovery_witness_found") is False,
        "acceptance_no_witness": acc.get("VERDICT_FLAGS", {}).get("FULL_DYNAMIC_WITNESS_FOUND") is False,
        "acceptance_unresolved": acc.get("FULL_TASK_G_V2") == "UNRESOLVED",
        "acceptance_primary_unresolved": acc.get("FINAL_VERDICT") == "UNRESOLVED",
        "p134_gate_not_formal": p134.get("gate_compliance", {}).get("formal_p13_3_gate_satisfied") is False,
        "validation_flag_consistent": acc.get("validation_pass") is True,
        "certified_false": acc.get("certified") is False,
        "px4_native_false": acc.get("PX4_NATIVE_BASELINE") is False,
        "report_mentions_limits": "物理不可行证明" in (REPORTS / "P13_REPORT.md").read_text(encoding="utf-8"),
    }
    payload = {
        "stage": "P13_VALIDATION",
        "PASS": bool(all(checks.values())),
        "checks": checks,
        "missing": missing,
        "json_errors": json_errors,
        "frozen_hash_mismatch": frozen_hash_mismatch,
        "model_sha256": sha(MODEL),
        "required_count": len(required),
        "present_count": len(required) - len(missing),
        "p13_rows": len(p134.get("rows", [])),
        "p13_report_bytes": (REPORTS / "P13_REPORT.md").stat().st_size if (REPORTS / "P13_REPORT.md").is_file() else 0,
        "note": "Read-back validation only; it does not assert global physical infeasibility.",
    }
    (REPORTS / "P13_VALIDATION.json").write_text(json.dumps(payload, indent=2), encoding="utf-8")
    print(json.dumps(payload, indent=2))


if __name__ == "__main__":
    main()
