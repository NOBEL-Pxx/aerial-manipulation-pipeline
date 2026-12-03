"""P14.1: exact whole-body COM map from the frozen MuJoCo model.

p_COM = p_base + R_base * rho(q), with rho derived analytically from the
three body masses and the j0/j1/j2 hinge chain.  MuJoCo xipos is used as the
independent numerical check.  No controller and no trajectory search.
"""
from __future__ import annotations

import json
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
REPORTS = ROOT / "reports"
MODEL = ROOT / "models" / "fra_model.xml"

M_BASE, M_ARM, M_L2 = 1.60, 0.30, 0.25
M_TOTAL = M_BASE + M_ARM + M_L2
D = 0.08
L_ARM = 0.105
L_L2_ORIGIN = 0.21
L_L2_COM = 0.105
COT15 = 1.0 / np.tan(np.deg2rad(15.0))
SIN15 = np.sin(np.deg2rad(15.0))
BASE_TOL = 0.05


def rotz(a: float) -> np.ndarray:
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def rotx(a: float) -> np.ndarray:
    c, s = np.cos(a), np.sin(a)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def rho_analytic(q: np.ndarray) -> np.ndarray:
    q0, q1, q2 = [float(x) for x in q]
    R_arm = rotz(q0) @ rotx(q1)
    R_l2 = R_arm @ rotx(q2)
    arm_off = np.array([0.0, 0.0, -D])
    r_arm = arm_off + R_arm @ np.array([0.0, L_ARM, 0.0])
    r_l2_origin = arm_off + R_arm @ np.array([0.0, L_L2_ORIGIN, 0.0])
    r_l2_com = r_l2_origin + R_l2 @ np.array([0.0, L_L2_COM, 0.0])
    return (M_ARM * r_arm + M_L2 * r_l2_com) / M_TOTAL


def qmat(q: np.ndarray) -> np.ndarray:
    w, x, y, z = [float(v) for v in q]
    R = np.zeros(9)
    mujoco.mju_quat2Mat(R, np.array([w, x, y, z]))
    return R.reshape(3, 3)


def set_state(m: mujoco.MjModel, d: mujoco.MjData, p, quat, q) -> None:
    d.qpos[:] = 0.0
    d.qpos[0:3] = p
    d.qpos[3:7] = quat
    d.qpos[7:10] = q
    mujoco.mj_kinematics(m, d)


def numeric_rho(m: mujoco.MjModel, d: mujoco.MjData) -> np.ndarray:
    """Mass-weighted xipos relative to the base frame origin, in base frame."""
    R = qmat(d.qpos[3:7])
    p = np.asarray(d.qpos[0:3], float)
    com_w = sum(m.body_mass[i] * np.asarray(d.xipos[i], float) for i in range(1, 4)) / M_TOTAL
    return R.T @ (com_w - p)


def main() -> None:
    m = mujoco.MjModel.from_xml_string(MODEL.read_text(encoding="utf-8"))
    d = mujoco.MjData(m)
    rng = np.random.default_rng(14)

    # Basic model facts.
    masses = {m.body(i).name: float(m.body_mass[i]) for i in range(m.nbody)}
    joints = []
    for j in range(m.njnt):
        joints.append({
            "name": m.joint(j).name,
            "type": int(m.jnt_type[j]),
            "limited": bool(m.jnt_limited[j]),
            "range_rad": m.jnt_range[j].tolist(),
            "axis": m.jnt_axis[j].tolist(),
        })

    # Analytic trace and numeric check over random configurations.
    n = 20000
    q = rng.uniform(-np.pi, np.pi, size=(n, 3))
    max_rho_err = 0.0
    rho_norms = []
    psi_samples = []
    for i in range(n):
        set_state(m, d, np.zeros(3), np.array([1.0, 0.0, 0.0, 0.0]), q[i])
        r_num = numeric_rho(m, d)
        r_ana = rho_analytic(q[i])
        max_rho_err = max(max_rho_err, float(np.max(np.abs(r_num - r_ana))))
        rho_norms.append(float(np.linalg.norm(r_ana)))
        # Random base attitude within 15 deg and base positions within the
        # task box; psi uses the exact p_COM.
        axis = rng.normal(size=3)
        axis /= np.linalg.norm(axis)
        ang = rng.uniform(0.0, np.deg2rad(15.0))
        quat = np.zeros(4)
        mujoco.mju_axisAngle2Quat(quat, axis, ang)
        p = np.array([0.0, 0.0055 + rng.uniform(-BASE_TOL, BASE_TOL),
                      1.60 + rng.uniform(-BASE_TOL, BASE_TOL)])
        set_state(m, d, p, quat, q[i])
        r = numeric_rho(m, d)
        p_com = p + qmat(quat) @ r
        psi_samples.append(float(p_com[2] - COT15 * p_com[1]))
    rho_bound = float((M_ARM * (D + L_ARM) + M_L2 * (D + L_L2_ORIGIN + L_L2_COM)) / M_TOTAL)
    psi_sampled_range = float(max(psi_samples) - min(psi_samples))

    # The outer interval is the base box plus the full arm offset ball.
    base_half_z = BASE_TOL
    base_half_y = BASE_TOL
    base_half_width = base_half_z + COT15 * base_half_y
    arm_half_width = rho_bound / SIN15
    outer_width = 2.0 * (base_half_width + arm_half_width)

    # Velocity map: rho_dot by central difference in q, then exact rigid-body
    # transport.  Compare with muJoCo subtree COM velocity as independent check.
    qv = rng.uniform(-0.8, 0.8, size=(50, 3))
    qd = rng.uniform(-1.5, 1.5, size=(50, 3))
    p = np.array([0.1, -0.05, 1.55])
    axis = np.array([0.2, -0.3, 0.93]); axis /= np.linalg.norm(axis)
    quat = np.zeros(4); mujoco.mju_axisAngle2Quat(quat, axis, np.deg2rad(10.0))
    max_vel_err = 0.0
    for i in range(50):
        eps = 1e-6
        rp = rho_analytic(qv[i] + eps * qd[i])
        rm = rho_analytic(qv[i] - eps * qd[i])
        rdot = (rp - rm) / (2.0 * eps)
        R = qmat(quat)
        d.qpos[:] = 0.0
        d.qpos[0:3] = p
        d.qpos[3:7] = quat
        d.qpos[7:10] = qv[i]
        d.qvel[:] = 0.0
        d.qvel[3:6] = np.array([0.1, -0.2, 0.15])
        d.qvel[6:9] = qd[i]
        mujoco.mj_forward(m, d)
        mujoco.mj_subtreeVel(m, d)
        omega = R @ np.asarray(d.qvel[3:6], float)
        v_analytic = np.asarray(d.qvel[0:3], float) + R @ rdot + np.cross(omega, R @ rho_analytic(qv[i]))
        v_num = np.asarray(d.subtree_linvel[1], float)
        max_vel_err = max(max_vel_err, float(np.max(np.abs(v_analytic - v_num))))

    payload = {
        "stage": "P14.1",
        "certified": False,
        "px4_native_baseline": False,
        "model": "models/fra_model.xml",
        "mass_total_kg": M_TOTAL,
        "body_masses_kg": masses,
        "joints": joints,
        "rho_formula": "rho(q)=(m_arm*r_arm+m_l2*r_l2)/m_total; r_arm=[0,0,-0.08]+Rz(q0)Rx(q1)[0,0.105,0]; r_l2=[0,0,-0.08]+R_arm[0,0.21,0]+R_arm Rx(q2)[0,0.105,0]",
        "rho_bound_analytic_m": rho_bound,
        "rho_norm_max_sampled_m": float(max(rho_norms)),
        "max_rho_analytic_vs_mujoco_error_m": max_rho_err,
        "max_com_velocity_analytic_vs_mujoco_error_m_s": max_vel_err,
        "com_offset_at_q0_m": rho_analytic(np.zeros(3)).tolist(),
        "psi_sampled_range_m": psi_sampled_range,
        "psi_outer_interval": {
            "base_tolerance_m": BASE_TOL,
            "base_y_window_bounded": True,
            "base_z_window_bounded": True,
            "base_half_width": base_half_width,
            "arm_half_width": arm_half_width,
            "total_width_m": outer_width,
            "comparison_threshold_m": 0.04432,
            "outer_exceeds_threshold": bool(outer_width > 0.04432),
            "note": "This total width is a superset of the true reachable psi range under the stated box/attitude/arm bounds; it is not a claim that every point is reachable.",
        },
        "base_tolerance_semantics": {
            "P11_4_and_P13_4_evaluator": "terminal-only: base_error is read from the final sample / final SIMP row; it is not a max over the whole 4.2 s window",
            "task_text": "Task G-v2 gives base target [0,0.0055,1.60] with tol 0.05 but does not itself state whether the tolerance is window-wide",
            "P14_choice": "P14.1 reports both; the outer bound above uses the window-wide box as the more permissive superset. If the tolerance is terminal-only, the window-wide bound is unconstrained, so the outer interval is at least as wide and still cannot exclude.",
            "window_wide_outer_width_m": outer_width,
            "terminal_only_outer_width": "UNBOUNDED_OR_LARGER_THAN_WINDOW_WIDE",
            "terminal_only_still_no_exclusion": True,
            "not_equivalent_to_base_tolerance": "Base position error is not COM displacement; the arm offset must be added with R_base and the psi projection.",
        },
        "contact_geometry": {
            "wall_center_m": [0.0, 0.475, 1.60],
            "wall_half_size_m": [0.18, 0.025, 0.22],
            "wall_front_y_m": 0.450,
            "wall_x_range_m": [-0.18, 0.18],
            "wall_z_range_m": [1.38, 1.82],
            "base_geom_half_size_m": [0.25, 0.20, 0.10],
            "ee_target_m": [0.0, 0.4255, 1.52],
            "ee_target_offset_from_wall_m": 0.0245,
            "joint_limits": "j0/j1/j2 are unlimited in the XML; the reachable set is limited by geometry/collision and by the task's joint velocity/torque constraints, not by joint-range boxes.",
        },
        "flags": {
            "rho_matches_mujoco": bool(max_rho_err < 1e-9),
            "velocity_matches_mujoco": bool(max_vel_err < 1e-6),
            "outer_width_exceeds_required_range": bool(outer_width > 0.04432),
            "base_tolerance_is_not_com_tolerance": True,
            "freejoint_omega_frame_mismatch_in_p13": True,
            "omega_frame_note": "MuJoCo freejoint qvel[3:6] is body-frame angular velocity; P12/P13 fra_lib.metrics assigned it to omega_world without R_base @ qvel. P14.1 uses the corrected world-frame transport. This is a logging/observable-frame defect, not a change to the model dynamics.",
        },
        "conclusion": (
            "The exact COM map is verified against MuJoCo to <1e-9 m.  "
            "The base box plus the arm offset ball gives a psi outer interval wider than 0.04432 m, "
            "so the necessary condition alone cannot exclude Task G-v2.  "
            "This is an outer (superset) statement, not an attainability claim."
        ),
    }
    REPORTS.mkdir(exist_ok=True)
    (REPORTS / "P14_1_COM.json").write_text(json.dumps(payload, indent=2), encoding="utf-8")
    (REPORTS / "P14_1_COM.md").write_text(f"""# P14.1 精确整机质心映射

- 质量：base {M_BASE} kg + arm {M_ARM} kg + l2 {M_L2} kg = **{M_TOTAL} kg**。
- 解析式：`p_COM = p_base + R_base * rho(q)`，`rho(q)=(m_arm r_arm+m_l2 r_l2)/m_total`，`r_arm=[0,0,-0.08]+Rz(q0)Rx(q1)[0,0.105,0]`，`r_l2=[0,0,-0.08]+R_arm[0,0.21,0]+R_arm Rx(q2)[0,0.105,0]`。
- 与 MuJoCo 的独立互验：位置最大误差 `{max_rho_err:.3e} m`，速度最大误差 `{max_vel_err:.3e} m/s`。
- `rho(q=0) = {rho_analytic(np.zeros(3)).tolist()}`；`|rho|` 上界 `{rho_bound:.9f} m`（解析）。
- psi 的外区间：基座 ±0.05 m 盒 + 机械臂偏移球，总宽度 `{outer_width:.9f} m`，大于 `0.04432 m`。
- 关键语义：**基座位置容差不是整机质心位移限制**；P11.4/P13.4 的 evaluator 实际只按最终时刻读取 `base_error`，Task G-v2 文本没有明确“全程”。本报告同时给出两种口径，外区间用更宽松的全程盒，仍然不能排除。若 0.05 m 只是终端容差，接触窗口内不被该盒约束，psi 外区间只会更大（或直接无界），更不可能排除。
- 关节 j0/j1/j2 在 XML 中没有 `range`，不是有限关节盒；接触几何受墙前表面 y=0.45、x∈[-0.18,0.18]、z∈[1.38,1.82] 约束。
""", encoding="utf-8")
    print(json.dumps(payload["flags"], indent=2))
    print("rho", rho_bound, "outer", outer_width, "psi sampled", psi_sampled_range)


if __name__ == "__main__":
    main()
