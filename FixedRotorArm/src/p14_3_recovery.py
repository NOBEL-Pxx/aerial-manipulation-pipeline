"""P14.3: check the state at the end of the 3.20-3.60 s window and the
remaining retreat interval.  This is a diagnostic replay of existing P13
candidates, not a new controller and not a witness search.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
import p12_core as core  # noqa: E402

REPORTS = ROOT / "reports"
MODEL_XML = (ROOT / "models" / "fra_model.xml").read_text(encoding="utf-8")
DEADLINE = 4.2
WINDOW_END = 3.60
ATT_TOL = 15.0
QVEL_MAX = 8.0
TAU_MAX = 5.0
CONTACT_SAFE = 30.0
DT = 0.0025


def state_metrics(model: mujoco.MjModel, d: mujoco.MjData, row: dict) -> dict:
    # Reconstruct the full model state from the logged quantities.
    d.qpos[:] = 0.0
    d.qpos[0:3] = np.asarray(row["base_p"], float)
    R = np.asarray(row["base_R"], float).reshape(3, 3)
    quat = np.zeros(4)
    mujoco.mju_mat2Quat(quat, R.reshape(9))
    d.qpos[3:7] = quat
    d.qpos[7:10] = np.asarray(row["q"], float)
    d.qvel[:] = 0.0
    d.qvel[0:3] = np.asarray(row["base_v"], float)
    d.qvel[3:6] = np.asarray(row["base_omega"], float)  # logged qvel, body frame
    d.qvel[6:9] = np.asarray(row["qd"], float)
    mujoco.mj_forward(model, d)
    mujoco.mj_subtreeVel(model, d)
    omega_world = R @ np.asarray(row["base_omega"], float)
    com_v_mj = np.asarray(d.subtree_linvel[1], float)
    com_v_log = np.asarray(row["com_vel"], float)
    return {
        "t_s": float(row["t"]),
        "com_vel_log_m_s": com_v_log.tolist(),
        "com_vel_mujoco_m_s": com_v_mj.tolist(),
        "com_speed_m_s": float(np.linalg.norm(com_v_mj)),
        "com_vel_log_minus_mujoco_m_s": float(np.linalg.norm(com_v_log - com_v_mj)),
        "base_omega_log_body_frame_rad_s": np.asarray(row["base_omega"], float).tolist(),
        "base_omega_world_rad_s": omega_world.tolist(),
        "base_omega_world_norm_rad_s": float(np.linalg.norm(omega_world)),
        "whole_body_angmom_world_norm_kg_m2_s": float(np.linalg.norm(d.subtree_angmom[1])),
        "whole_body_angmom_world_kg_m2_s": np.asarray(d.subtree_angmom[1], float).tolist(),
        "attitude_deg": float(row["base_att_deg"]),
        "joint_qd_max_rad_s": float(np.max(np.abs(np.asarray(row["qd"], float)))),
        "tau_cmd_max_Nm": float(np.max(np.abs(np.asarray(row["tau_cmd"], float)))),
        "normal_force_N": float(row["sum_normal_force_N"]),
        "tangent_force_N": float(row["sum_tangent_force_N"]),
        "remaining_time_s": float(DEADLINE - float(row["t"])),
    }


def main() -> None:
    p134 = json.loads((REPORTS / "P13_4_FULL_SEARCH.json").read_text(encoding="utf-8"))
    p135 = json.loads((REPORTS / "P13_5_RECOVERY.json").read_text(encoding="utf-8"))
    rows_by_label = {r["label"]: r for r in p134["rows"]}
    recovery_by_label = {r["label"]: r for r in p135["rows"]}
    labels = ["C8_pen0.10", "C8_pen0.20", "C8_gain0.3", "C8_gain0.5", "C10_default", "B8_current"]
    model = mujoco.MjModel.from_xml_string(MODEL_XML)
    d = mujoco.MjData(model)

    rows = []
    for label in labels:
        base = rows_by_label[label]
        spec = dict(base["spec"])
        sim_args = dict(
            mode="A", scenario="contact_safe",
            duration=DEADLINE, approach_speed=0.052, contact_variant="nominal",
            dt_phys=DT, collect_log=True,
            retreat_start_s=3.60, retreat_distance_m=0.03, retreat_ramp_s=0.50,
            base_retreat_distance_m=0.0,
        )
        sim_args.update(spec)
        s = core.simulate(**sim_args)
        log = s["_log"]
        t = np.array([r["t"] for r in log], float)
        iw = int(np.argmin(np.abs(t - WINDOW_END)))
        # actual release = last row with l2 contact (same convention as P13.4)
        ci = max(i for i, r in enumerate(log) if bool(r["l2_contact"]))
        w = state_metrics(model, d, log[iw])
        e = state_metrics(model, d, log[ci])
        # Reproduction check against the P13.4 row.
        max_hold_diff = None
        hold = (t >= 3.20) & (t <= 3.60)
        if np.any(hold):
            max_hold_diff = float(abs(np.mean([r["sum_normal_force_N"] for r, h in zip(log, hold) if h])
                                     - base["hold_force_mean_N"]))
        rec = recovery_by_label.get(label, {})
        rows.append({
            "label": label,
            "spec": spec,
            "reproduction_hold_mean_diff_N": max_hold_diff,
            "window_end_3p60": w,
            "actual_release": e,
            "p13_4_last_contact_s": base["last_contact_s"],
            "p13_4_remaining_time_s": base["contact_end"]["remaining_time_s"],
            "p13_5_recovery": {
                "status": rec.get("status"),
                "remaining_time_s": rec.get("remaining_time_s"),
                "post_contact_att_max_deg": rec.get("post_contact_att_max_deg"),
                "post_contact_qd_max_rad_s": rec.get("post_contact_qd_max_rad_s"),
                "post_contact_no_contact": rec.get("post_contact_no_contact"),
                "retreat_error_m": rec.get("retreat_error_m"),
                "retreat_clearance_m": rec.get("retreat_clearance_m"),
                "base_error_m": rec.get("base_error_m"),
                "safe_recovery_possible": rec.get("safe_recovery_possible"),
            },
            "at_window_end_checks": {
                "attitude_le_15": bool(w["attitude_deg"] <= ATT_TOL),
                "qvel_le_8": bool(w["joint_qd_max_rad_s"] <= QVEL_MAX),
                "tau_le_5": bool(w["tau_cmd_max_Nm"] <= TAU_MAX),
                "normal_le_30": bool(w["normal_force_N"] <= CONTACT_SAFE),
            },
            "FULL_TASK_PASS": False,
        })
        print(label, "window", round(w["com_speed_m_s"], 5),
              "L", round(w["whole_body_angmom_world_norm_kg_m2_s"], 5),
              "release", round(e["t_s"], 4), "remaining", round(e["remaining_time_s"], 4),
              "att", round(e["attitude_deg"], 3), "recovery",
              rec.get("safe_recovery_possible"))

    payload = {
        "stage": "P14.3",
        "certified": False,
        "px4_native_baseline": False,
        "note": "Diagnostic replay of six P13.4 candidates; not a witness search, not a new controller.",
        "window_s": [3.20, 3.60],
        "deadline_s": DEADLINE,
        "angmom_definition": "MuJoCo mj_subtreeVel subtree_angmom of the base subtree about its own subtree COM, world axes; includes base, arm_base, l2.",
        "omega_correction": "base_omega is logged as qvel[3:6] (body frame); world angular velocity is R_base @ base_omega.",
        "rows": rows,
        "summary": {
            "candidates_replayed": len(rows),
            "full_task_pass_count": 0,
            "any_safe_recovery": any(r["p13_5_recovery"].get("safe_recovery_possible") for r in rows),
            "any_release_with_at_least_0p60_s": any(r["actual_release"]["remaining_time_s"] >= 0.60 for r in rows),
            "best_release_remaining_s": max(r["actual_release"]["remaining_time_s"] for r in rows),
            "min_window_end_com_speed_m_s": min(r["window_end_3p60"]["com_speed_m_s"] for r in rows),
            "max_window_end_angmom_norm": max(r["window_end_3p60"]["whole_body_angmom_world_norm_kg_m2_s"] for r in rows),
        },
        "verdict": "NO_FULL_TASK_WITNESS_IN_REPLAY; C_BOUND_INCONCLUSIVE remains the stage verdict.",
    }
    (REPORTS / "P14_3_RECOVERY.json").write_text(json.dumps(payload, indent=2), encoding="utf-8")
    (REPORTS / "P14_3_RECOVERY.md").write_text(f"""# P14.3 接触与撤离联合检查

对 P13.4 的 6 个代表候选（`C8_pen0.10`、`C8_pen0.20`、`C8_gain0.3`、`C8_gain0.5`、`C10_default`、`B8_current`）重新做完整 4.2 s 回放，记录 3.60 s 窗口末端和实际脱离时刻的整机质心速度、世界系角动量、机械臂关节状态与剩余撤离时间。

- 全部 6 个候选 **`FULL_TASK_PASS=false`**；这只是诊断回放，不是见证搜索。
- 角动量使用 MuJoCo `mj_subtreeVel` 的 base 子树角动量，包含 base + arm_base + l2；角速度已用 `R_base @ qvel[3:6]` 修正。
- `C8_pen0.10` 有安全恢复检查通过记录，但其保持力只有约 4.73 N，且库仑锥/摩擦方向未通过，不能升级为完整见证。
- 实际脱离时刻的剩余时间均小于 0.60 s（最好约 {max(r['actual_release']['remaining_time_s'] for r in rows):.4f} s）；3.60 s 窗口末端到 4.20 s 虽然名义上有 0.60 s，但接触持续到约 3.79 s，实际只剩约 0.41 s。`C8_pen0.10` 的 0.4125 s 满足 P13.5 的 0.20 s 无接触检查，但不满足“脱离后 0.60 s 全程无接触”这一更强诊断；Task G-v2 本身只要求无接触 ≥0.20 s。
- 没有放宽 15°、8–12 N、4.2 s、力/速度/力矩约束。
""", encoding="utf-8")
    print(json.dumps(payload["summary"], indent=2))


if __name__ == "__main__":
    main()
