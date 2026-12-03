# -*- coding: utf-8 -*-
"""oswam_round7_manifest.py -- round7 数组清单与 pins（PREREG_round7 §10）

枚举 30 个 trial 的 data.npz/diag.npz/summary.json、两个 anchor、标定记录，
并钉住冻结件（权重、runner、source 副本、预注册、addendum、已签基线、canonical）。
只读，不产生任何 trial。

用法：python -X utf8 oswam_round7_manifest.py
"""
import hashlib
import json
import sys
from pathlib import Path

BASE = Path(__file__).resolve().parent
R7 = BASE / "results" / "oswam_round7"
CL = R7 / "closed_loop" / "R7_H128_S0"
ANC = R7 / "anchors"
CAL = R7 / "calibration"
SEEDS = list(range(5101, 5131))


def _sha(p: Path) -> str:
    h = hashlib.sha256(); h.update(p.read_bytes()); return h.hexdigest()


def _entry(p: Path):
    rel = str(p.relative_to(BASE)).replace("\\", "/")
    return rel, {"bytes": p.stat().st_size, "sha256": _sha(p)}


def main() -> int:
    entries, missing = {}, []
    for s in SEEDS:
        d = CL / ("seed_%d" % s)
        for name in ("data.npz", "diag.npz", "summary.json"):
            p = d / name
            if p.exists():
                k, v = _entry(p); entries[k] = v
            else:
                missing.append(str(p.relative_to(BASE)).replace("\\", "/"))
    for anc in ("A0_5101", "OLD120_5101"):
        for name in ("data.npz", "diag.npz", "summary.json"):
            p = ANC / anc / name
            if p.exists():
                k, v = _entry(p); entries[k] = v
    for p in sorted(CAL.glob("*.json")):
        k, v = _entry(p); entries[k] = v

    pins = {}
    for key, p in {
        "weights": R7 / "weights/weights_h128_s0_round2fmt.npz",
        "runner": BASE / "oswam_round7_closedloop.py",
        "driver": BASE / "oswam_round7_run.py",
        "report_script": BASE / "oswam_round7_report.py",
        "source_teleop": R7 / "source/teleop_m1.py",
        "source_tasks": R7 / "source/w7_2p4c_tasks.py",
        "prereg": R7 / "PREREG_round7.md",
        "addendum": R7 / "PREREG_round7_addendum_1.md",
        "result": R7 / "result_round7.json",
        "final_runs": R7 / "final_runs.json",
        "anchors_json": ANC / "anchors.json",
        "calibration_summary": CAL / "calibration_summary.json",
        "weights_export_meta": BASE / "results/oswam_round6/exports/weights_h128_s0_export.json",
        "old_weights": BASE / "results/oswam_round1/runs/round2/weights_ep3200.npz",
        "round5b_result": BASE / "results/oswam_round5b/result_round5b.json",
        "round2_result": BASE / "results/oswam_round1/result_round2.json",
        "lambda_curve_round3": BASE / "results/oswam_round3/lambda_curve.json",
        "canonical_teleop": BASE / "teleop_m1.py",
        "canonical_tasks": BASE / "w7_2p4c_tasks.py",
    }.items():
        pins[key] = {"path": str(p.relative_to(BASE)).replace("\\", "/"),
                     "sha256": _sha(p) if p.exists() else None,
                     "exists": p.exists()}
    doc = {
        "what": "round7 闭环迁移验证的数组清单与冻结件 pins（PREREG §10）",
        "seeds": SEEDS, "arm": "R7_H128_S0",
        "counts": {"expected_trials": len(SEEDS),
                   "data_npz": sum(1 for k in entries if k.startswith("results/oswam_round7/closed_loop") and k.endswith("data.npz")),
                   "diag_npz": sum(1 for k in entries if k.startswith("results/oswam_round7/closed_loop") and k.endswith("diag.npz")),
                   "summary_json": sum(1 for k in entries if k.startswith("results/oswam_round7/closed_loop") and k.endswith("summary.json")),
                   "anchor_entries": sum(1 for k in entries if "/anchors/" in k),
                   "calibration_jsons": sum(1 for k in entries if "/calibration/" in k)},
        "pins": pins, "files": entries, "missing": missing,
        "criterion": "δpk 用自洽口径 max|thr−mean(thr[-60:])|；summary.dpk_N 为原生字段，仅并列登记",
        "write_scope": "本块只写 results/oswam_round7/**；round1–round6 只读",
    }
    p = R7 / "data_sha_round7.json"
    p.write_text(json.dumps(doc, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print("[MANIFEST] data=%d diag=%d summary=%d anchors=%d cal=%d missing=%d -> %s %d B %s"
          % (doc["counts"]["data_npz"], doc["counts"]["diag_npz"], doc["counts"]["summary_json"],
             doc["counts"]["anchor_entries"], doc["counts"]["calibration_jsons"],
             len(missing), p.name, p.stat().st_size, _sha(p)[:16]))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
