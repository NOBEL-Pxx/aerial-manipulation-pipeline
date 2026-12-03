"""P13.3: frozen Task G-v2 finite-horizon necessary bounds and outer approximation."""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
REPORTS = ROOT / "reports"
M = 2.15
G = 9.81
MU = 0.5
COT15 = 1.0 / np.tan(np.deg2rad(15.0))
T = 0.4
HALF_WINDOW = 0.05


def main() -> None:
    fn = np.arange(8.0, 12.0 + 1e-9, 1.0)
    # Minimum vertical thrust at the 15 deg attitude cap for a required normal force.
    tz = fn * COT15
    # Two friction directions: down (body moving up) and up (body moving down).
    a_fric_down = (tz - M * G - MU * fn) / M
    a_fric_up = (tz - M * G + MU * fn) / M
    # For a constant upward acceleration, the minimum peak-to-peak excursion over
    # an interval of length T is a*T^2/8 (start at top, v0=-aT/2, end at top).
    # The "half window" is half of that peak-to-peak excursion, i.e. a*T^2/16.
    min_exc_down = a_fric_down * T ** 2 / 8.0
    min_exc_up = a_fric_up * T ** 2 / 8.0
    a_min_strict = float(np.min(a_fric_up))  # friction opposes downward sliding
    min_exc_strict_pp = float(a_min_strict * T ** 2 / 8.0)
    min_exc_strict_half = float(a_min_strict * T ** 2 / 16.0)
    constant_10_half = float((10.0 * COT15 - M * G - MU * 10.0) / M * T ** 2 / 16.0)
    constant_8_down_half = float((8.0 * COT15 - M * G - MU * 8.0) / M * T ** 2 / 16.0)

    bands = []
    for i, f in enumerate(fn):
        bands.append({
            "fn_N": float(f),
            "vertical_thrust_at_15deg_N": float(tz[i]),
            "total_thrust_min_N": float(np.hypot(f, tz[i])),
            "a_if_friction_down_m_s2": float(a_fric_down[i]),
            "a_if_friction_up_m_s2": float(a_fric_up[i]),
            "min_peak_to_peak_down_m": float(min_exc_down[i]),
            "min_half_excursion_down_m": float(min_exc_down[i] / 2.0),
            "min_peak_to_peak_up_m": float(min_exc_up[i]),
            "min_half_excursion_up_m": float(min_exc_up[i] / 2.0),
            "fits_half_window_if_down": bool(min_exc_down[i] / 2.0 <= HALF_WINDOW),
            "fits_half_window_if_up": bool(min_exc_up[i] / 2.0 <= HALF_WINDOW),
        })

    payload = {
        "stage": "P13.3",
        "certified": False,
        "px4_native_baseline": False,
        "task_definition_frozen": {
            "force_target_N": 10.0,
            "force_tol_N": 2.0,
            "force_band_N": [8.0, 12.0],
            "hold_window_s": [3.20, 3.60],
            "base_attitude_tol_deg": 15.0,
            "base_position_tol_m": HALF_WINDOW,
            "motor_thrust_N": [0.0, 20.0],
            "joint_torque_Nm": [-5.0, 5.0],
            "joint_velocity_rad_s": 8.0,
            "deadline_s": 4.2,
            "no_contact_hold_s": 0.20,
            "retreat_target_tol_m": 0.02,
            "contact_target_tol_m": 0.02,
        },
        "important_semantics": {
            "force_band_is_not_constant_10N": True,
            "10N_target_is_not_the_same_as_8_12N_band": True,
            "comment": "The frozen target is 10 +/- 2 N; a constant 10 N trajectory is a stronger sufficient-style candidate, not the task definition.",
        },
        "point_mass_bands": bands,
        "constant_10N": {
            "half_window_needed_m": constant_10_half,
            "half_window_allowed_m": HALF_WINDOW,
            "fits": bool(constant_10_half <= HALF_WINDOW),
            "status": "NECESSARY_CONDITION_VIOLATION_POINT_MASS",
        },
        "strict_point_mass_8_to_12N": {
            "a_min_when_friction_opposes_downward_sliding_m_s2": a_min_strict,
            "min_peak_to_peak_excursion_m": min_exc_strict_pp,
            "min_half_excursion_m": min_exc_strict_half,
            "allowed_half_window_m": HALF_WINDOW,
            "fits": bool(min_exc_strict_half <= HALF_WINDOW),
            "status": "NECESSARY_CONDITION_VIOLATION_POINT_MASS_ONLY",
            "scope": "constant upward acceleration bound over 8-12 N and 15 deg with friction opposing sliding; not a full multi-body proof",
        },
        "relaxed_point_mass_8N": {
            "half_window_needed_m": constant_8_down_half,
            "allowed_half_window_m": HALF_WINDOW,
            "fits": bool(constant_8_down_half <= HALF_WINDOW),
            "status": "RELAXED_CANDIDATE_ONLY",
            "reason": "uses downward friction while the initial v_z is downward; see P13.2",
        },
        "full_system_outer_approximation": {
            "status": "NOT_RIGOROUSLY_CONSTRUCTED",
            "why": (
                "The full system can move the arm relative to the base; the base-z tolerance "
                "is not the COM-z excursion, and the task imposes no base velocity bound.  "
                "A box over Fn, thrust, friction, base and joint states is therefore not yet an "
                "outer approximation that contains all full-system trajectories."
            ),
            "no_full_infeasibility_claim": True,
        },
        "candidate_gate": {
            "pass_to_p13_4_strict": False,
            "status": "NO_RIGOROUS_FULL_SYSTEM_NECESSARY_GATE",
            "reason": (
                "No full-system outer approximation was constructed, so no candidate can be "
                "certified as having passed a full-system necessary-condition screen.  "
                "The 8 N candidate is at most an exploratory input."
            ),
            "witness_declared": False,
            "note": "The P13.4 sweep is therefore exploratory, not a formally gated witness search.",
        },
    }
    (REPORTS / "P13_3_TASK_BOUNDS.json").write_text(json.dumps(payload, indent=2), encoding="utf-8")
    lines = ["# P13.3 有限时域必要条件与任务边界", "",
             "**冻结任务：10 ± 2 N，3.20–3.60 s；不是恒 10 N，也不是把 8–12 N 写成 10 N。**", "",
             "| Fn (N) | T_z @15° (N) | T_total min (N) | a(摩擦向下) | a(摩擦向上) | 最小半偏移(向下) | 最小半偏移(向上) |",
             "|---:|---:|---:|---:|---:|---:|---:|"]
    for b in bands:
        lines.append(f"| {b['fn_N']:.0f} | {b['vertical_thrust_at_15deg_N']:.3f} | {b['total_thrust_min_N']:.3f} | "
                     f"{b['a_if_friction_down_m_s2']:.3f} | {b['a_if_friction_up_m_s2']:.3f} | "
                     f"{b['min_half_excursion_down_m']:.4f} | {b['min_half_excursion_up_m']:.4f} |")
    lines += ["",
              f"- 恒 10 N 点质量需要半窗口 `{constant_10_half:.5f} m` > `0.05 m`：`NECESSARY_CONDITION_VIOLATION_POINT_MASS`。",
              f"- 8–12 N 带、摩擦始终反抗下滑时，最小向上加速度 `{a_min_strict:.4f} m/s²`，0.4 s 内最小半偏移 `{min_exc_strict_half:.4f} m` > `0.05 m`：点质量模型下违反，但不能升级为完整多体不可行证明。",
              f"- 8 N 有利摩擦候选需要半窗口 `{constant_8_down_half:.5f} m`，形式上可放进 0.05 m，但 P13.2 已判定其摩擦方向不成立，只能是 `RELAXED_CANDIDATE_ONLY`。",
              "- 完整系统外近似尚未严格构造：基座位移容差不是整机质心位移容差，且任务没有基座速度上限；不能据此宣称全系统不可行。",
              "- P13.4 严格门控未满足：没有完整系统外近似，8 N 候选最多只能作为探索性输入，不能声明通过必要条件初筛。", "",
              "## 接触窗口内允许变化的量（待完整搜索检查）", "",
              "- 法向/竖直质心速度变化：由 8–12 N 冲量给出 3.2–4.8 N·s 法向冲量；竖直冲量受推力轴、重力和摩擦方向共同约束。",
              "- 质心/基座位置：基座 ±0.05 m 是任务约束；整机质心没有单独的位置容差，但机械臂行程和碰撞约束仍需检查。",
              "- 机械臂相对基座运动、接触模式（滑动/粘着）与摩擦状态：P13.4 必须在完整 MuJoCo 中显式记录，不能由点质量模型代替。"]
    (REPORTS / "P13_3_TASK_BOUNDS.md").write_text("\n".join(lines), encoding="utf-8")
    print(json.dumps({"constant_10_half": constant_10_half,
                      "strict_half_exc": min_exc_strict_half,
                      "strict_fits": bool(min_exc_strict_half <= HALF_WINDOW),
                      "relaxed_8_half": constant_8_down_half}, indent=2))


if __name__ == "__main__":
    main()
