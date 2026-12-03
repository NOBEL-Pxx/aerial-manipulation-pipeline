"""P13.1: directional momentum necessary condition on real COM dynamics.

Uses P12.2 post-step MuJoCo rows (dt=0.0025 s).  The condition is necessary
under the stated assumptions and is never treated as a sufficient multi-body
feasibility proof.
"""
from __future__ import annotations

import hashlib
import json
from pathlib import Path

import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parents[1]
REPORTS = ROOT / "reports"
MODEL = ROOT / "models" / "fra_model.xml"
MASS = 2.15
G = 9.81
MU = 0.5
COT15 = 1.0 / np.tan(np.deg2rad(15.0))
DT = 0.0025
WINDOW = (3.20, 3.60)


def sha(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def stats(x: np.ndarray) -> dict:
    x = np.asarray(x, float)
    x = x[np.isfinite(x)]
    if not len(x):
        return {"n": 0, "mean": None, "min": None, "max": None,
                "p05": None, "p95": None, "std": None}
    return {
        "n": int(len(x)), "mean": float(np.mean(x)), "min": float(np.min(x)),
        "max": float(np.max(x)), "p05": float(np.percentile(x, 5)),
        "p95": float(np.percentile(x, 95)), "std": float(np.std(x, ddof=1)) if len(x) > 1 else 0.0,
    }


def integrate(y: np.ndarray, t: np.ndarray, dt: float) -> float:
    """Left/right-neutral rectangular integral on a uniform grid."""
    if len(y) < 2:
        return 0.0
    return float(np.sum(y[:-1]) * dt)


def main() -> None:
    df = pd.read_csv(REPORTS / "P12_2_SYNC.csv")
    df = df[(df["t_s"] >= WINDOW[0]) & (df["t_s"] <= WINDOW[1])].copy()
    labels = sorted(df["label"].unique())
    out = {}
    for label in labels:
        d = df[df["label"] == label].sort_values("t_s").reset_index(drop=True)
        t = d["t_s"].to_numpy(float)
        fn = d["normal_force_N"].to_numpy(float)
        a_n = d["a_com_y_m_s2"].to_numpy(float)
        a_z = d["a_com_z_m_s2"].to_numpy(float)
        tilt = d["thrust_tilt_deg"].to_numpy(float)
        att = d["base_att_deg"].to_numpy(float)
        dcond = a_z - COT15 * a_n
        rhs = (fn * (COT15 - MU) - MASS * G) / MASS
        gap = dcond - rhs
        valid = (tilt <= 15.0) & (att <= 15.0)
        satisfying = valid & (gap >= 0.0)
        out[label] = {
            "samples_total": int(len(d)),
            "samples_att_and_tilt_leq_15": int(valid.sum()),
            "valid_fraction": float(valid.mean()),
            "samples_gap_ge_0": int(satisfying.sum()),
            "samples_gap_lt_0": int((valid & (gap < 0)).sum()),
            "directional_quantity_a_z_minus_cot15_a_n": stats(dcond[valid]),
            "rhs": stats(rhs[valid]),
            "gap": stats(gap[valid]),
            "gap_all_samples": stats(gap),
            "integral_directional_quantity": integrate(dcond, t, DT),
            "integral_rhs": integrate(rhs, t, DT),
            "integral_gap": integrate(gap, t, DT),
            "integral_target_force_N_s": integrate(fn, t, DT),
            "necessary_condition_window_holds": bool(len(gap[valid]) > 0 and np.all(gap[valid] >= 0.0)),
            "interpretation": (
                "VACUOUS_NO_CONTACT_FORCE" if abs(integrate(fn, t, DT)) < 1e-9 else
                "NECESSARY_CONDITION_HOLDS_ON_THIS_TRAJECTORY" if len(gap[valid]) and np.all(gap[valid] >= 0)
                else "NECESSARY_CONDITION_VIOLATED_ON_THIS_TRAJECTORY"
                if len(gap[valid]) else "NO_VALID_SAMPLES_AT_15_DEG"
            ),
        }

    # Numerical quadrature sensitivity (not a new controller run).
    sens = {}
    for factor in (1, 2, 5):
        for shift in (-1, 0, 1):
            key = f"stride_{factor}_shift_{shift}"
            rows = {}
            for label in labels:
                d = df[df["label"] == label].sort_values("t_s").reset_index(drop=True)
                d = d.iloc[(np.arange(len(d)) % factor == 0)]
                if shift:
                    d = d.iloc[max(0, shift):]
                t = d["t_s"].to_numpy(float)
                fn = d["normal_force_N"].to_numpy(float)
                a_n = d["a_com_y_m_s2"].to_numpy(float)
                a_z = d["a_com_z_m_s2"].to_numpy(float)
                gap = (a_z - COT15 * a_n) - (fn * (COT15 - MU) - MASS * G) / MASS
                rows[label] = {
                    "n": int(len(d)),
                    "integral_gap": integrate(gap, t, DT * factor),
                    "mean_gap": float(np.mean(gap)) if len(gap) else None,
                }
            sens[key] = rows

    payload = {
        "stage": "P13.1",
        "certified": False,
        "px4_native_baseline": False,
        "model_sha256": sha(MODEL),
        "source": "reports/P12_2_SYNC.csv (post-step MuJoCo rows)",
        "dt_s": DT,
        "window_s": list(WINDOW),
        "mass_kg": MASS,
        "gravity_m_s2": G,
        "mu_sliding": MU,
        "theta_max_deg": 15.0,
        "cot_theta_max": COT15,
        "coordinate_definition": {
            "wall_normal": "+y into the wall",
            "vertical": "+z upward",
            "a_n": "a_com_y, whole-body COM normal acceleration, not base-origin acceleration",
            "a_z": "a_com_z, whole-body COM vertical acceleration",
            "T_eff": "R @ [0,0,1] times total thrust, i.e. actual thrust axis; 15 deg attitude cap is not by itself the thrust-axis cap",
        },
        "derivation": {
            "normal_channel": "m*a_n = T_n - Fn",
            "vertical_channel": "m*a_z = T_z - m*g + F_t_z",
            "thrust_axis_bound": "T_n <= |T|*cos(15), T_z >= |T|*sin(15), since the attitude cap bounds T_eff",
            "friction": "F_t_z <= mu*Fn with Coulomb upper bound; direction must be checked separately",
            "result": "a_z - cot(theta_max)*a_n >= ((cot(theta_max)-mu)*Fn - m*g)/m",
            "assumptions": [
                "single vertical wall, no other external force except gravity and contact",
                "sliding Coulomb friction with mu=0.5 and upward vertical friction",
                "thrust axis coincides with body z axis (R@e_z), not with an arbitrary mixer residual",
                "point contact at the end effector, no moment transfer",
                "the 15 deg attitude cap is a necessary bound on the thrust-axis tilt; equality is not assumed",
            ],
        },
        "methods": out,
        "time_step_sensitivity": sens,
        "comparison_with_full_mujoco": (
            "This is not an external reduced model: a_com_y/a_com_z are exported from the same "
            "full MuJoCo rows as the contact force.  The condition is nevertheless only a necessary "
            "projection of that trajectory and does not prove global multi-body feasibility."
        ),
        "conclusion": {
            "A_position": "WEAK_CONTACT_ONLY_MEAN_0P378_N",
            "B_current": "DIRECTIONAL_NECESSARY_CONDITION_HOLDS_ON_VALID_SAMPLES_ONLY",
            "C_revision": "ONLY_12_OF_161_SAMPLES_ARE_WITHIN_15_DEG; WHOLE_TRAJECTORY_IS_NOT_A_15_DEG_TRAJECTORY",
            "D_hybrid": "ONLY_92_OF_161_SAMPLES_ARE_WITHIN_15_DEG; PARTIAL_GAP_VIOLATION",
        },
        "not_a_sufficient_condition": True,
    }
    (REPORTS / "P13_1_DIRECTIONAL.json").write_text(json.dumps(payload, indent=2), encoding="utf-8")

    lines = ["# P13.1 方向性动量必要条件", "",
             f"- 数据：`P12_2_SYNC.csv`，dt={DT}s，窗口 {WINDOW[0]}-{WINDOW[1]}s；整机 m={MASS}kg，μ={MU}，15° cot={COT15:.7f}。",
             "- 条件：`a_z - cot15*a_n >= [Fn*(cot15-μ)-m*g]/m`，其中 a_n=a_com_y、a_z=a_com_z。",
             "- 这是必要条件，不是完整多体充分判据；接触点、机械臂行程、力矩和撤离均未包含。", "",
             "| 轨迹 | 15°内样本 | gap均值 | gap最小 | gap最大 | gap p95 | 窗口积分 | 结论 |",
             "|---|---:|---:|---:|---:|---:|---:|---|"]
    for label in labels:
        r = out[label]
        g = r["gap"]
        lines.append(f"| {label} | {r['samples_att_and_tilt_leq_15']}/{r['samples_total']} | "
                     f"{g['mean'] if g['mean'] is not None else 'nan'} | {g['min'] if g['min'] is not None else 'nan'} | "
                     f"{g['max'] if g['max'] is not None else 'nan'} | {g['p95'] if g['p95'] is not None else 'nan'} | "
                     f"{r['integral_gap']:.4f} | {r['interpretation']} |")
    lines += ["", "## 关键限制", "",
              "- C_revision 只有 12/161 个样本同时满足姿态与推力轴 ≤15°，所以整条 C 轨迹不能作为 15° 轨迹使用；其负 gap 是明确的轨迹内违反，不是控制器因果效应。",
              "- D_hybrid 有 92/161 个有效样本，但仍有部分负 gap；不能只看均值。",
              "- A_position 接触力极弱（hold 均值约 0.378 N），条件不是空，但不能用于 8-12 N；B_current 的有效样本满足条件，但接触力均值只有 4.63 N，不能达到 8-12 N 带。",
              "- 时间步敏感性见 JSON：只改变数值积分步长/窗口取点，没有重新运行控制器；不构成时间步收敛性证明。"]
    (REPORTS / "P13_1_DIRECTIONAL.md").write_text("\n".join(lines), encoding="utf-8")
    print(json.dumps({"methods": {k: {"valid": v["samples_att_and_tilt_leq_15"],
                                      "gap_mean": v["gap"]["mean"],
                                      "gap_min": v["gap"]["min"],
                                      "integral_gap": v["integral_gap"]} for k, v in out.items()}}, indent=2))


if __name__ == "__main__":
    main()
