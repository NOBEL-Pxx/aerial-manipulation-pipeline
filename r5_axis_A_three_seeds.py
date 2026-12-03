"""0° 构型 · A 配置（close .85 / depth .08）3 seeds 验收。

protocol: results/r5_axis_torque_fix/three_seeds_A/protocol.md
判据逐字沿用：lift≥80 mm、slip≤5 mm、contact≥95%、force_peak≤4 N、tau≤0.05 N·m；余量只作报告，不作门槛。
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent
ASSET = "assets/mounted_arl_so101_down_axis_x_candidate.usda"
OUT = ROOT / "results" / "r5_axis_torque_fix" / "three_seeds_A"
TAU_CAP = 0.05
CLOSE, DEPTH = 0.85, 0.08
SEEDS = (4801, 4802, 4803)


def sha256(p: Path) -> str | None:
    return hashlib.sha256(p.read_bytes()).hexdigest() if p.exists() else None


def arm_proxy(folder: Path) -> dict:
    p = folder / "contact_torque.npz"
    if not p.exists():
        return {}
    a = np.load(p)["data"]
    m = a[:, 1].astype(int) == 3
    if not m.any():
        return {}
    tau = np.linalg.norm(a[m][:, 5:8], axis=1)
    f = a[m][:, 8:10].sum(axis=1)
    k = int(np.argmax(tau))
    return {"tau_lift_peak_Nm": float(tau[k]),
            "tau_pct_of_cap": round(100.0 * float(tau[k]) / TAU_CAP, 2),
            "arm_proxy_mm": round(1000.0 * float(tau[k]) / max(1e-9, float(f[k])), 3),
            "force_sum_at_peak_N": round(float(f[k]), 4)}


def run_seed(py: str, seed: int) -> dict:
    folder = OUT / f"seed_{seed}"
    folder.mkdir(parents=True, exist_ok=True)
    if (folder / "summary.json").exists():
        raise RuntimeError("refuse overwrite: " + str(folder))
    cmd = [py, "-u", "-X", "utf8", "teleop_m1.py", "--headless",
           "--physical-grasp", "--grasp-1p7", "--grip-adaptive",
           "--hover-controller", "v3", "--follower-asset", ASSET,
           "--grasp-seed", str(seed), "--grasp-jitter", ".003",
           "--grasp-close", repr(CLOSE), "--grip-center-depth", repr(DEPTH),
           "--grasp-output", str(folder), "--hold", "0"]
    (folder / "command.json").write_text(json.dumps(cmd, indent=2), encoding="utf-8")
    t0 = time.time()
    with (folder / "console.log").open("w", encoding="utf-8") as fh:
        rc = subprocess.run(cmd, cwd=ROOT, stdout=fh, stderr=subprocess.STDOUT,
                            timeout=1800).returncode
    s = {}
    if (folder / "summary.json").exists():
        s = json.loads((folder / "summary.json").read_text(encoding="utf-8"))
    ax = s.get("gripper_axis_world")
    axis_deg = (None if not ax else
                math.degrees(math.acos(max(-1.0, min(1.0, float(ax[0]) / max(1e-12, math.sqrt(sum(v * v for v in ax))))))))
    rec = {"seed": seed, "exit": rc, "wall_s": round(time.time() - t0, 1),
           "pass_": s.get("pass_"), "abort": s.get("abort"),
           "lift_min_mm": s.get("lift_min_mm"),
           "slip_mm": s.get("hold_relative_slip_mm"),
           "contact_pct": s.get("bilateral_contact_pct"),
           "force_peak_N": s.get("force_peak_N"),
           "tau_lift_peak_Nm": s.get("tau_lift_peak_Nm"),
           "grip_center_error_mm": s.get("grip_center_final_error_mm"),
           "axis_vs_body_x_deg": axis_deg,
           "npz_sha256": {p.name: sha256(p) for p in sorted(folder.glob("*.npz"))}}
    rec.update(arm_proxy(folder))
    return rec


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--python", default=sys.executable)
    args = ap.parse_args()
    if (OUT / "result.json").exists():
        raise SystemExit("refuse overwrite: " + str(OUT / "result.json"))
    OUT.mkdir(parents=True, exist_ok=True)
    recs = [run_seed(args.python, s) for s in SEEDS]
    passed = sum(1 for r in recs if r["pass_"] is True)
    result = {
        "task": "0deg A-config 3 seeds (criteria unchanged, margin report-only)",
        "protocol": "results/r5_axis_torque_fix/three_seeds_A/protocol.md",
        "config": {"asset": ASSET, "asset_sha256": sha256(ROOT / ASSET),
                   "grasp_close": CLOSE, "grip_center_depth": DEPTH,
                   "seeds": list(SEEDS), "grasp_jitter": 0.003,
                   "source_sha256": {"teleop_m1.py": sha256(ROOT / "teleop_m1.py"),
                                     "grasp_1p7.py": sha256(ROOT / "grasp_1p7.py"),
                                     "r5_axis_A_three_seeds.py": sha256(Path(__file__))}},
        "seeds": recs,
        "decision": {"passed": passed == 3, "k_of_3": passed,
                     "criteria_unchanged": True, "margin_report_only": True,
                     "tau_max_unchanged": True},
        "honesty": ("3 seeds 差异只来自 --grasp-jitter .003（payload 初始位姿 ±3 mm，预注册随机化）；"
                    "同 seed 复跑是确定性重放不进分母；余量 7.2% 只作报告不作门槛；"
                    "k/3 就如实记 k/3，不补跑不挑 seed。"),
    }
    (OUT / "result.json").write_text(json.dumps(result, ensure_ascii=False, indent=2),
                                     encoding="utf-8")
    print(json.dumps(result["decision"], ensure_ascii=False), flush=True)
    for r in recs:
        print("%s pass=%s lift=%.3f slip=%s contact=%s tau=%.6f pct=%.2f arm=%.3f axis=%.6f abort=%s"
              % (r["seed"], r["pass_"], r["lift_min_mm"] or 0, r["slip_mm"], r["contact_pct"],
                 r["tau_lift_peak_Nm"] or -1, r["tau_pct_of_cap"] or -1, r["arm_proxy_mm"] or -1,
                 r["axis_vs_body_x_deg"] or -1, (r["abort"] or {}).get("reason")), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
