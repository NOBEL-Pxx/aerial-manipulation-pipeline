"""P14.2: finite-horizon necessary condition for the 0.4 s contact window.

Derivation (world frame, e_y positive from the robot into the wall):
  psi = z_COM - cot(15 deg) * y_COM
  contact normal on the robot is -F_n e_y, friction |f_z| <= mu F_n.
  With thrust T along body z tilted by theta <= 15 deg from world z:
  psi_ddot = [T(cos(theta)-cot15 sin(theta)) + f_z + cot15 F_n - m g]/m
           >= [F_n(cot15-mu)-m g]/m.
  The first bracket is non-negative because sin(15-theta)>=0; no horizontal
  acceleration assumption is needed.

For F_n in [8,12] N, mu=0.5, the lower bound is attained at 8 N.
"""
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
T_WIN = 0.4


def main() -> None:
    # Lower acceleration bound as a function of normal force.
    fn = np.linspace(8.0, 12.0, 4001)
    a0 = (fn * (COT15 - MU) - M * G) / M
    a_8 = float(a0[0])
    a_12 = float(a0[-1])
    dv = a_8 * T_WIN
    dr = a_8 * T_WIN ** 2 / 8.0

    # Independent numerical re-derivation of the minimum range over constant
    # acceleration paths with a0 and arbitrary initial speed.
    v0_grid = np.linspace(-a_8 * T_WIN, a_8 * T_WIN, 20001)
    dt = 0.0001
    t = np.arange(0.0, T_WIN + dt / 2, dt)
    ranges = []
    for v0 in v0_grid:
        psi = v0 * t + 0.5 * a_8 * t ** 2
        ranges.append(float(psi.max() - psi.min()))
    numeric_min_range = float(min(ranges))
    v0_at_min = float(v0_grid[int(np.argmin(ranges))])

    # A second independent check: direct closed-form minimization at
    # v0=-a0*T/2 gives endpoints equal and midpoint extremum.
    psi_center = -a_8 * T_WIN / 2 * (T_WIN / 2) + 0.5 * a_8 * (T_WIN / 2) ** 2
    psi_end = -a_8 * T_WIN / 2 * T_WIN + 0.5 * a_8 * T_WIN ** 2
    closed_min_range = float(abs(psi_end - psi_center))

    # Exact numbers from the requested check.
    requested_dv = 0.88649
    requested_range = 0.04432
    payload = {
        "stage": "P14.2",
        "certified": False,
        "px4_native_baseline": False,
        "assumptions": [
            "whole-body mass m = 2.15 kg (base 1.60 + arm 0.30 + l2 0.25); the 7.92 kg wall is excluded",
            "contact is continuous on a 0.40 s window and the wall normal reaction on the robot is -F_n e_y with e_y into the wall",
            "F_n in [8,12] N; the lower bound uses 8 N",
            "sliding friction obeys |f_z| <= mu F_n with mu=0.5; the worst case for psi is f_z=-mu F_n",
            "body-z thrust tilt theta <= 15 deg from world z; no bound on horizontal acceleration is required",
            "the COM z/y used in psi are the exact whole-body COM, not the base origin",
        ],
        "derivation": {
            "psi": "z_COM - cot(15 deg) y_COM",
            "psi_ddot": "[T(cos(theta)-cot15 sin(theta)) + f_z + cot15 F_n - m g]/m",
            "nonnegative_term": "T(cos(theta)-cot15 sin(theta)) = T sin(15 deg-theta)/sin(15 deg) >= 0 for theta<=15 deg",
            "lower_bound": "[F_n(cot15-mu)-m g]/m",
            "T_window": T_WIN,
            "a0_at_8N_m_s2": a_8,
            "a0_at_12N_m_s2": a_12,
            "delta_psi_dot_lower_m_s": dv,
            "range_psi_lower_m": dr,
            "closed_form_min_range_m": closed_min_range,
            "numerical_min_range_m": numeric_min_range,
            "v0_at_numeric_min_m_s": v0_at_min,
            "requested_delta_psi_dot_m_s": requested_dv,
            "requested_range_m": requested_range,
            "delta_psi_dot_diff_m_s": dv - requested_dv,
            "range_diff_m": dr - requested_range,
            "delta_psi_dot_matches_requested": bool(abs(dv - requested_dv) <= 1e-4),
            "range_matches_requested": bool(abs(dr - requested_range) <= 1e-4),
            "independent_checks": {
                "constant_acceleration_grid_min_matches": bool(abs(numeric_min_range - dr) <= 1e-7),
                "closed_form_matches": bool(abs(closed_min_range - dr) <= 1e-12),
                "range_identity": "min over v0 of range(v0*t + a0*t^2/2) = a0*T^2/8, attained at v0=-a0*T/2",
            },
        },
        "outer_interval": {
            "source": "P14_1_COM.json",
            "rho_bound_m": None,
            "base_half_width_m": None,
            "arm_half_width_m": None,
            "total_width_m": None,
            "threshold_m": requested_range,
            "exceeds_threshold": None,
            "proof": (
                "For any admissible state in the stated box, |rho(q)| <= rho_bound by the triangle inequality; "
                "for any base rotation R with angle <=15 deg, |(e_z-cot15 e_y)^T R rho| <= |e_z-cot15 e_y| |rho| = rho_bound/sin15. "
                "Adding the base z/y box half-width gives an interval of width 2*(0.05+cot15*0.05+rho_bound/sin15), "
                "which contains every admissible psi value. It is a superset, not an assertion that every point is reachable."
            ),
            "conclusion": "OUTER_RANGE_EXCEEDS_0P04432; the necessary condition alone cannot exclude Task G-v2.",
        },
        "verdict": "C_BOUND_INCONCLUSIVE",
        "stop_rule": "No further small-scan optimization stage under the same assumptions; P14.4 is optional and budget-limited.",
    }
    com = json.loads((REPORTS / "P14_1_COM.json").read_text(encoding="utf-8"))
    oi = com["psi_outer_interval"]
    payload["outer_interval"].update({
        "rho_bound_m": com["rho_bound_analytic_m"],
        "base_half_width_m": oi["base_half_width"],
        "arm_half_width_m": oi["arm_half_width"],
        "total_width_m": oi["total_width_m"],
        "exceeds_threshold": oi["outer_exceeds_threshold"],
    })
    (REPORTS / "P14_2_BOUND.json").write_text(json.dumps(payload, indent=2), encoding="utf-8")
    (REPORTS / "P14_2_BOUND.md").write_text(f"""# P14.2 有限时域必要条件

## 命题

在以下假设下：整机质量 m={M} kg；0.40 s 连续接触；墙对机器人的法向反力为 `-F_n e_y`，`F_n∈[8,12] N`；滑动摩擦 `|f_z|≤μF_n`，μ={MU}；机身 z 轴相对世界 z 的倾角 θ≤15°；`ψ=z_COM-cot15°·y_COM`，有

```text
ψ̈ = [T(cosθ-cot15° sinθ) + f_z + cot15° F_n - m g]/m
   ≥ [F_n(cot15°-μ)-m g]/m
```

`T(cosθ-cot15°sinθ)=T sin(15°-θ)/sin15°≥0`，因此不需要假设水平加速度为零。取最小法向力 8 N：

```text
ψ̈ ≥ {a_8:.9f} m/s²
Δψ̇ ≥ {dv:.9f} m/s
range(ψ) ≥ {dr:.9f} m
```

独立复核：对 `v0∈[-a0T,a0T]` 的常加速度路径做 20001 点网格，最小 range 为 `{numeric_min_range:.9f} m`，与闭式 `a0T²/8` 一致；请求值 `{requested_dv}` / `{requested_range}` 的差分别为 `{dv-requested_dv:.3e}` / `{dr-requested_range:.3e}`。

## 外近似

P14.1 的 `rho` 上界为 `{com['rho_bound_analytic_m']:.9f} m`；基座 ±0.05 m 盒加上机械臂偏移球得到 psi 外区间总宽度 **{oi['total_width_m']:.9f} m**，严格大于 `{requested_range} m`。该区间是超集，证明不排除任何满足假设的真实轨迹；它也不能证明任务可行。因此这一必要条件**不能排除** Task G-v2。

## 判定

`C_BOUND_INCONCLUSIVE`。同一假设下停止重复小规模扫描。
""", encoding="utf-8")
    print(json.dumps({
        "a0_8": a_8, "dv": dv, "range": dr,
        "numeric_min_range": numeric_min_range,
        "v0_min": v0_at_min,
        "closed": closed_min_range,
        "outer": oi["total_width_m"],
    }, indent=2))


if __name__ == "__main__":
    main()
