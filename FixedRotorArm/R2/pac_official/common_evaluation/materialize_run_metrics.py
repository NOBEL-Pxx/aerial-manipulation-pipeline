"""Materialize per-run metrics.json from the common evaluation output.

The original run_01 metrics.json used solve_times over all 15,000 log rows,
which diluted the mean by the 10x control decimation. The revised files report
the mean over the 1,500 actual NMPC calls and keep both quantities labelled.
"""
import json
import shutil
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
metrics = json.loads((HERE / "pac_runs_metrics.json").read_text(encoding="utf-8"))

for run_id, run_dir in {
    "run_01": ROOT / "original_runs" / "run_01_example4",
    "run_02": ROOT / "original_runs" / "run_02_example4_status",
}.items():
    target = run_dir / "metrics.json"
    if target.exists() and not (run_dir / "metrics_v1.json").exists():
        shutil.copy2(target, run_dir / "metrics_v1.json")
    payload = dict(metrics[run_id])
    payload["revision"] = (
        "r2-rev2: solve_time_mean_ms is over actual NMPC calls (n=1,500); "
        "solve_time_mean_all_logged_rows_ms preserves the old 15,000-row dilution."
    )
    target.write_text(json.dumps(payload, indent=2, ensure_ascii=False), encoding="utf-8")
    print(target)
