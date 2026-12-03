"""0° 构型：接触力矩上升来源的离线分解（不改判据、不跑仿真）。

读 5 个 run 的 `contact_torque.npz`（列：t, phase, center_xyz, tau_xyz, force_fixed, force_moving），
按相位给：|tau| 峰值及其时刻的 tau 分量/两指力/GRIP_CENTER 位置，并用 |tau|/F 作力臂代理量。

对照三构型：+Y 侧向（90.010°）、legacy m90（7.311°）、精确修正 0°（0.0004°）。

输出：results/r5_yaw0/axis_torque_diag.json
"""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "results" / "r5_yaw0" / "axis_torque_diag.json"

RUNS = {
    "axis_x_4801b": "results/r5_yaw0/grasp_axis_x_seed_4801b",
    "axis_x_4802": "results/r5_yaw0/grasp_axis_x_seed_4802",
    "axis_x_4803": "results/r5_yaw0/grasp_axis_x_seed_4803",
    "m90_new_7p311": "results/r5_yaw0/sweep/m90_new",
    "m0_90p010": "results/r5_yaw0/sweep/m0_current",
}
PHASE_NAME = {0: "arm_setup", 1: "approach", 2: "close_grip_center", 3: "lift", 4: "hold"}


def analyze(folder: Path) -> dict:
    z = np.load(folder / "contact_torque.npz")
    a = z["data"]
    out = {"rows": int(a.shape[0])}
    by_phase = {}
    for ph in sorted(set(a[:, 1].astype(int).tolist())):
        m = a[:, 1].astype(int) == ph
        tau = a[m][:, 5:8]
        ftau = np.linalg.norm(tau, axis=1)
        k = int(np.argmax(ftau))
        forces = a[m][k][8:10]
        f_mean = float(np.mean(a[m][:, 8:10].sum(axis=1)))
        by_phase[PHASE_NAME.get(ph, "phase%d" % ph)] = {
            "frames": int(m.sum()),
            "tau_peak_Nm": float(ftau[k]),
            "tau_peak_vec": [round(float(v), 6) for v in tau[k]],
            "tau_mean_Nm": float(np.mean(ftau)),
            "force_at_peak_fixed_N": round(float(forces[0]), 4),
            "force_at_peak_moving_N": round(float(forces[1]), 4),
            "force_sum_mean_N": round(f_mean, 4),
            "center_at_peak_m": [round(float(v), 5) for v in a[m][k][2:5]],
            "arm_proxy_mm": round(1000.0 * float(ftau[k]) / max(1e-9, float(forces.sum())), 3),
        }
    out["by_phase"] = by_phase
    lift = by_phase.get("lift", {})
    out["lift_tau_peak_Nm"] = lift.get("tau_peak_Nm")
    out["lift_arm_proxy_mm"] = lift.get("arm_proxy_mm")
    return out


def main() -> int:
    out = {}
    for tag, rel in RUNS.items():
        folder = ROOT / rel
        if not (folder / "contact_torque.npz").exists():
            out[tag] = {"missing": True}
            continue
        out[tag] = analyze(folder)
    caps = 0.05
    summary = {
        tag: {"lift_tau_peak_Nm": v.get("lift_tau_peak_Nm"),
              "lift_arm_proxy_mm": v.get("lift_arm_proxy_mm"),
              "pct_of_cap": (None if v.get("lift_tau_peak_Nm") is None
                             else round(100.0 * v["lift_tau_peak_Nm"] / caps, 2))}
        for tag, v in out.items()
    }
    doc = {"task": "0deg axis torque rise decomposition (offline, no sim)",
           "tau_cap_Nm": caps, "summary": summary, "runs": out,
           "note": ("arm_proxy = |tau_peak| / (force_fixed+force_moving) 只是力臂代理量；"
                    "tau 是两指接触力对 GRIP_CENTER 的矩和，npz 未存单指分解，故不能直接归因到某一指。")}
    OUT.parent.mkdir(parents=True, exist_ok=True)
    if OUT.exists():
        raise SystemExit("refuse overwrite: " + str(OUT))
    OUT.write_text(json.dumps(doc, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(summary, ensure_ascii=False, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
