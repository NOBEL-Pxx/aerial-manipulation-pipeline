"""P0: freeze S2.2-I2E-T artifacts without modifying them.

The manifest is additive: it hashes the existing T/S artifacts and records the
formal closeout semantics. It never rewrites a source result.
"""
from __future__ import annotations

import hashlib
import json
import platform
import sys
from datetime import datetime
from pathlib import Path

SOURCE = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\CARO_Synthesis")
OUT = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\FixedRotorArm\s2_2_closeout")

ARTIFACT_GLOBS = [
    "S2_2I2E_T_DEV_REPORT.md",
    "s22i2e_t*.json",
    "s22i2e_t*.csv",
    "s22i2e_t*.npz",
    "s22i2e_s3_s5.json",
    "s22i2e_s3_c1.json",
    "s22i2e_s_verify.json",
    "s22i2e_s5_acceptance.json",
    "S2_2I2E_S_DEV_REPORT.md",
]


def sha256(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    found = sorted({p for pattern in ARTIFACT_GLOBS for p in SOURCE.glob(pattern) if p.is_file()})
    entries = []
    for p in found:
        st = p.stat()
        entries.append({
            "name": p.name,
            "bytes": st.st_size,
            "mtime_ns": st.st_mtime_ns,
            "sha256": sha256(p),
        })

    manifest = {
        "stage": "P0_freeze_S2.2-I2E-T",
        "created_at": datetime.now().astimezone().isoformat(timespec="seconds"),
        "source_root": str(SOURCE),
        "branch_root": str(OUT.parent),
        "immutable": True,
        "certified": False,
        "formal_conclusions": {
            "SAFE_TASK_PROGRESS": True,
            "INDEPENDENT_RESTORATION": False,
            "NEW_DYNAMIC_WITNESS": False,
            "certified": False,
            "legacy_task_pass": False,
            "terminal_dwell_pass": False,
            "continuous_dwell_certified": False,
            "replay_executed": True,
            "replay_predicates_pass": False,
        },
        "semantic_guards": {
            "normalized_violation_reduction": 0.9808,
            "normalized_violation_reduction_is_task_success_rate": False,
            "task_completion_rate": None,
            "task_completion_rate_note": "No task-completion-rate value is authorized by I2E-T.",
            "local_12d_20d_failure_is_physical_infeasibility_proof": False,
            "local_failure_scope": "current 12/20-dimensional local parameter subspace only",
            "stage1_dependency": "A+C1 safety filter; not cold-start independent restoration",
        },
        "source_artifacts": entries,
        "source_artifact_count": len(entries),
        "verification": {
            "hash_algorithm": "SHA-256",
            "method": "read-only hashes of existing files; no source file opened for writing",
            "python": sys.version.split()[0],
            "platform": platform.platform(),
        },
    }

    (OUT / "S2_2I2E_T_FREEZE.json").write_text(
        json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    with (OUT / "S2_2I2E_T_FREEZE_SHA256.csv").open("w", encoding="utf-8", newline="") as f:
        f.write("name,bytes,sha256\n")
        for e in entries:
            f.write(f"{e['name']},{e['bytes']},{e['sha256']}\n")

    print(f"frozen {len(entries)} artifacts")
    print(OUT / "S2_2I2E_T_FREEZE.json")


if __name__ == "__main__":
    main()
