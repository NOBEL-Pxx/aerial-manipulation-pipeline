"""0° 构型：接触力矩余量修复（策略旋钮 A/B + 加旋钮后的等价性证明 E）。

protocol: results/r5_axis_torque_fix/protocol.md
判据不换：lift≥80 mm、slip≤5 mm、contact≥95%、tau_lift_peak≤0.05 N·m、force_peak≤4 N；
预注册余量目标：tau_lift_peak ≤ 0.0450 N·m（上限 90%，≈力臂 22 mm）。

步骤 E 用默认旋钮跑一次，与 grasp_axis_x_seed_4801b 的 npz 比 SHA，证明加旋钮没改行为。
"""

from __future__ import annotations

import argparse
import hashlib
import json
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent
ASSET = "assets/mounted_arl_so101_down_axis_x_candidate.usda"
BASELINE = ROOT / "results" / "r5_yaw0" / "grasp_axis_x_seed_4801b"
OUT_DEFAULT = ROOT / "results" / "r5_axis_torque_fix"
TAU_CAP = 0.05
MARGIN_TARGET = 0.0450
PHASE_LIFT = 3


def sha256(p: Path) -> str | None:
    return hashlib.sha256(p.read_bytes()).hexdigest() if p.exists() else None


def npz_shas(folder: Path) -> dict:
    return {p.name: sha256(p) for p in sorted(folder.glob("*.npz"))}


def arm_proxy(folder: Path) -> dict:
    p = folder / "contact_torque.npz"
    if not p.exists():
        return {}
    a = np.load(p)["data"]
    m = a[:, 1].astype(int) == PHASE_LIFT
    if not m.any():
        return {"lift_frames": 0}
    tau = np.linalg.norm(a[m][:, 5:8], axis=1)
    f = a[m][:, 8:10].sum(axis=1)
    k = int(np.argmax(tau))
    return {"lift_frames": int(m.sum()),
            "tau_lift_peak_Nm": float(tau[k]),
            "tau_pct_of_cap": round(100.0 * float(tau[k]) / TAU_CAP, 2),
            "arm_proxy_mm": round(1000.0 * float(tau[k]) / max(1e-9, float(f[k])), 3),
            "force_sum_at_peak_N": round(float(f[k]), 4)}


def run(py: str, out: Path, tag: str, close: float, depth: float) -> dict:
    folder = out / tag
    folder.mkdir(parents=True, exist_ok=True)
    if (folder / "summary.json").exists():
        raise RuntimeError("refuse overwrite: " + str(folder))
    cmd = [py, "-u", "-X", "utf8", "teleop_m1.py", "--headless",
           "--physical-grasp", "--grasp-1p7", "--grip-adaptive",
           "--hover-controller", "v3", "--follower-asset", ASSET,
           "--grasp-seed", "4801", "--grasp-jitter", ".003",
           "--grasp-close", repr(close), "--grip-center-depth", repr(depth),
           "--grasp-output", str(folder), "--hold", "0"]
    (folder / "command.json").write_text(json.dumps(cmd, indent=2), encoding="utf-8")
    t0 = time.time()
    with (folder / "console.log").open("w", encoding="utf-8") as fh:
        rc = subprocess.run(cmd, cwd=ROOT, stdout=fh, stderr=subprocess.STDOUT,
                            timeout=1800).returncode
    s = {}
    if (folder / "summary.json").exists():
        s = json.loads((folder / "summary.json").read_text(encoding="utf-8"))
    rec = {"tag": tag, "cmd": cmd, "exit": rc, "wall_s": round(time.time() - t0, 1),
           "knobs": {"grasp_close": close, "grip_center_depth": depth},
           "pass_": s.get("pass_"), "abort": s.get("abort"),
           "lift_min_mm": s.get("lift_min_mm"),
           "slip_mm": s.get("hold_relative_slip_mm"),
           "contact_pct": s.get("bilateral_contact_pct"),
           "force_peak_N": s.get("force_peak_N"),
           "tau_lift_peak_Nm": s.get("tau_lift_peak_Nm"),
           "grip_center_final_error_mm": s.get("grip_center_final_error_mm"),
           "gripper_axis_world": s.get("gripper_axis_world"),
           "npz_sha256": npz_shas(folder)}
    rec.update(arm_proxy(folder))
    return rec


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out-dir", default=str(OUT_DEFAULT))
    ap.add_argument("--python", default=sys.executable)
    ap.add_argument("--steps", default="E,A,B")
    args = ap.parse_args()
    out = Path(args.out_dir)
    if (out / "result.json").exists():
        raise SystemExit("refuse overwrite: " + str(out / "result.json"))
    out.mkdir(parents=True, exist_ok=True)
    plan = {
        "E": ("E_default_equivalence", 0.9, 0.08),
        "A": ("A_grasp_close_0p85", 0.85, 0.08),
        "B": ("B_depth_0p10", 0.9, 0.10),
        "C": ("C_close_0p85_depth_0p09", 0.85, 0.09),
        "D": ("D_close_0p80_depth_0p10", 0.80, 0.10),
    }
    recs = []
    for key in [k.strip() for k in args.steps.split(",") if k.strip()]:
        tag, close, depth = plan[key]
        recs.append(run(args.python, out, tag, close, depth))

    base_npz = npz_shas(BASELINE)
    step_e = next((r for r in recs if r["tag"].startswith("E_")), None)
    equiv = {"baseline_dir": str(BASELINE.relative_to(ROOT)).replace("\\", "/"),
             "baseline_npz": base_npz}
    if step_e is not None:
        diffs = [k for k, v in base_npz.items() if step_e["npz_sha256"].get(k) != v]
        equiv.update({"default_matches_4801b": not diffs and bool(base_npz),
                      "differing_keys": diffs,
                      "default_npz": step_e["npz_sha256"]})

    cand = [r for r in recs if not r["tag"].startswith("E_") and r["pass_"]]
    best = min(cand, key=lambda r: r["tau_lift_peak_Nm"] or 9.9) if cand else None
    result = {
        "task": "0deg contact-torque margin fix (strategy knobs, criteria unchanged)",
        "protocol": "results/r5_axis_torque_fix/protocol.md",
        "asset": ASSET,
        "asset_sha256": sha256(ROOT / ASSET),
        "source_sha256": {"grasp_1p7.py": sha256(ROOT / "grasp_1p7.py"),
                          "teleop_m1.py": sha256(ROOT / "teleop_m1.py")},
        "tau_cap_Nm": TAU_CAP, "margin_target_Nm": MARGIN_TARGET,
        "equivalence": equiv, "candidates": recs,
        "decision": {"best_candidate": best["tag"] if best else None,
                     "best_tau_lift_peak_Nm": best["tau_lift_peak_Nm"] if best else None,
                     "best_arm_proxy_mm": best["arm_proxy_mm"] if best else None,
                     "meets_margin_target": bool(best and (best["tau_lift_peak_Nm"] or 9.9) <= MARGIN_TARGET),
                     "three_seed_run": False,
                     "tau_max_unchanged": True},
        "honesty": ("旋钮默认值等于原硬编码值，等价性靠步 E 与 4801b 的 npz SHA 逐位比较；"
                    "contact_torque.npz 无单指分解，力臂是 |tau|/F 代理量，不归因到单指。"),
    }
    (out / "result.json").write_text(json.dumps(result, ensure_ascii=False, indent=2),
                                     encoding="utf-8")
    print(json.dumps(result["decision"], ensure_ascii=False), flush=True)
    print(json.dumps({"equivalence": equiv.get("default_matches_4801b"),
                      "differing": equiv.get("differing_keys")}, ensure_ascii=False), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
