"""P13.2: contact-consistency audit of the P12.4 8 N reduced candidate."""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
REPORTS = ROOT / "reports"
M = 2.15
G = 9.81
TZ = 29.85640646055102
FN = 8.0
MU = 0.5
FRICTION_DOWN = 4.0
A_ASSUMED = (TZ - M * G - FRICTION_DOWN) / M
T_WINDOW = 0.4


def main() -> None:
    p124 = json.loads((REPORTS / "P12_4_DYNAMIC.json").read_text(encoding="utf-8"))
    w = p124["minimum_allowed_band_witness"]["witness"]
    v0 = float(w["v0_m_s"])
    vT = float(w["vT_m_s"])
    a = A_ASSUMED
    # Constant-acceleration signed vertical trajectory under the P12.4 assumption.
    t = np.linspace(0.0, T_WINDOW, 1601)
    e = 0.05 + v0 * t + 0.5 * a * t ** 2
    vz = v0 + a * t
    zero_cross = float(t[np.argmin(np.abs(vz))])

    # If friction always opposes sliding, the sign changes at vz=0.  Recompute
    # the piecewise acceleration implied by Coulomb friction at |Ft|=mu*Fn.
    a_down = (TZ - M * G + MU * FN) / M   # v_z<0: friction up
    a_up = (TZ - M * G - MU * FN) / M     # v_z>0: friction down
    # Find the crossing time and the excursion for the same v0; this is the
    # trajectory the same initial state would actually follow.
    t1 = -v0 / a_down
    e1 = 0.05 + v0 * t1 + 0.5 * a_down * t1 ** 2
    if t1 < T_WINDOW:
        e2 = e1 + 0.5 * a_up * (T_WINDOW - t1) ** 2
        v2 = a_up * (T_WINDOW - t1)
    else:
        e2 = 0.05 + v0 * T_WINDOW + 0.5 * a_down * T_WINDOW ** 2
        v2 = v0 + a_down * T_WINDOW

    payload = {
        "stage": "P13.2",
        "certified": False,
        "px4_native_baseline": False,
        "candidate": {
            "source": "P12.4 minimum_allowed_band_witness",
            "fn_N": FN,
            "vertical_thrust_N": TZ,
            "assumed_friction_vertical_N": -FRICTION_DOWN,
            "assumed_friction_direction": "downward",
            "assumed_acceleration_m_s2": a,
            "e0_m": w["e0_m"],
            "v0_m_s": v0,
            "eT_m": w["eT_m"],
            "vT_m_s": vT,
            "min_e_m": float(np.min(e)),
            "max_e_m": float(np.max(e)),
            "zero_cross_s": zero_cross,
            "within_0p05_m": bool(np.min(e) >= 0.0 and np.max(e) <= 0.05),
        },
        "checks": {
            "contact_point_on_wall": {
                "status": "NOT_AVAILABLE",
                "reason": "the P12.4 construction is a point-mass vertical channel; it has no EE position or wall geometry",
            },
            "normal_force_nonnegative": {
                "status": "PASS",
                "value_N": FN,
                "note": "constant positive normal force is assumed, not computed from contact",
            },
            "coulomb_cone": {
                "status": "PASS_AT_BOUNDARY",
                "value_N": FRICTION_DOWN,
                "limit_N": MU * FN,
                "note": "4 N equals mu*Fn; any smaller normal force would violate the cone",
            },
            "sliding_friction_direction": {
                "status": "FAIL",
                "initial_vz_m_s": v0,
                "required_direction_at_t0": "upward (opposes downward sliding)",
                "assumed_direction": "downward",
                "reason": "friction sign is fixed downward for the whole window, but v_z starts negative and crosses zero",
            },
            "zero_relative_tangential_velocity_if_sticking": {
                "status": "NOT_APPLICABLE",
                "reason": "the candidate does not model sticking; it assumes sliding friction",
            },
            "friction_direction_after_vz_sign_change": {
                "status": "FAIL",
                "vz_sign_change": "negative to positive",
                "required_change": "friction must reverse from upward to downward",
                "modeled_change": "none",
            },
            "arm_stroke_speed_torque": {
                "status": "NOT_AVAILABLE",
                "reason": "no arm kinematics, joint state, Jacobian, torque or actuator model in the reduced candidate",
            },
            "wall_contact_and_clearance": {
                "status": "NOT_AVAILABLE",
                "reason": "no contact point or retreat geometry",
            },
        },
        "piecewise_friction_replay": {
            "a_down_m_s2": a_down,
            "a_up_m_s2": a_up,
            "t_cross_s": float(t1),
            "e_cross_m": float(e1),
            "e_end_m": float(e2),
            "v_end_m_s": float(v2),
            "min_e_m": float(min(0.05, e1)),
            "max_e_m": float(max(0.05, e1, e2)),
            "within_0p05_m": bool(min(0.05, e1) >= 0.0 and max(0.05, e1, e2) <= 0.05),
            "note": "Same initial state, but friction opposes sliding instead of staying downward.",
        },
        "status": "RELAXED_POINT_MASS_TRAJECTORY",
        "full_multibody_dynamic_witness": False,
        "reason": (
            "The candidate violates the sliding-friction direction at t=0 (downward motion with "
            "downward-assumed friction), has no wall contact point, no arm stroke/speed/torque, "
            "and no retreat.  Its positive margin is therefore only a relaxed net-force calculation."
        ),
        "allowed_labels": ["RELAXED_POINT_MASS_TRAJECTORY"],
        "forbidden_labels": ["DYNAMIC_WITNESS_FOUND", "FULL_DYNAMIC_WITNESS_FOUND"],
    }
    (REPORTS / "P13_2_CONTACT_CONSISTENCY.json").write_text(json.dumps(payload, indent=2), encoding="utf-8")
    (REPORTS / "P13_2_CONTACT_CONSISTENCY.md").write_text(f"""# P13.2 8 N 简化轨迹的接触一致性

**结论：`RELAXED_POINT_MASS_TRAJECTORY`，不是完整多体见证。**

- 法向力 8 N 非负，但只是常数假设；摩擦 4 N 恰在 `μFn=4 N` 锥边界上，没有余量。
- 候选把竖直摩擦固定为向下；初始 `v_z={v0:.4f} m/s` 向下运动，真实滑动摩擦必须向上。方向从第一帧就不一致。
- `v_z` 在窗口内由负变正；真实摩擦必须反向，候选没有模式切换。
- 候选没有接触点是否在墙面、末端行程/速度/力矩、撤离几何和 0.20 s 无接触检查。
- 按同初态、让摩擦真正反向滑动重放：`e_cross={e1:.4f} m`、`e_end={e2:.4f} m`，是否在 ±0.05 m 内：`{min(0.05, e1) >= 0.0 and max(0.05, e1, e2) <= 0.05}`。
- 因此只能作为有利摩擦假设下的净力外层候选，不能升级为完整任务见证。
""", encoding="utf-8")
    print(json.dumps(payload["checks"], indent=2))
    print(json.dumps(payload["piecewise_friction_replay"], indent=2))


if __name__ == "__main__":
    main()
