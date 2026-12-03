"""P13.4: preliminary full-MuJoCo candidate search for Task G-v2.

No new controller is invented.  The candidate set is a small parameter sweep
around the existing P12/C baseline plus the frozen Task G-v2 evaluator.  This is
not a global optimization and not a claim of a full dynamic witness.
"""
from __future__ import annotations

import hashlib
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
REPORTS = ROOT / "reports"
MODEL = ROOT / "models" / "fra_model.xml"
sys.path.insert(0, str(ROOT / "src"))
import p12_core as new  # noqa: E402

M = 2.15
HOLD = (3.20, 3.60)
DWELL = (3.05, 3.60)
CONTACT_TARGET = np.array([0.0, 0.4255, 1.52])
RETREAT_TARGET = np.array([0.0, 0.3955, 1.52])
BASE_TARGET = np.array([0.0, 0.0055, 1.60])
TOL_M = 0.02
BASE_TOL = 0.05
CLEAR_TOL = 0.02
NO_CONTACT = 0.20
ATT_TOL = 15.0
FORCE_SAFE = 30.0
QVEL_MAX = 8.0
TAU_MAX = 5.0
DEADLINE = 4.2
FORCE_TARGET = 10.0
FORCE_TOL = 2.0


def sha(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def longest_run(mask: np.ndarray, dt: float) -> float:
    best = cur = 0
    for flag in mask:
        cur = cur + 1 if bool(flag) else 0
        best = max(best, cur)
    return float(best * dt)


def evaluate(s: dict, label: str, spec: dict) -> dict:
    log = s["_log"]
    final = log[-1]
    t = np.array([r["t"] for r in log], float)
    l2 = np.array([r["l2_contact"] for r in log], bool)
    l1 = np.array([r["l1_contact"] for r in log], bool)
    basec = np.array([r["base_contact"] for r in log], bool)
    fn = np.array([r["sum_normal_force_N"] for r in log], float)
    ft = np.array([r["sum_tangent_force_N"] for r in log], float)
    ee = np.array([r["ee"] for r in log], float)
    base = np.array([r["base_p"] for r in log], float)
    att = np.array([r["base_att_deg"] for r in log], float)
    qd = np.array([r["qd"] for r in log], float)
    tau = np.array([r["tau_cmd"] for r in log], float)
    tau_app = np.array([r["tau_applied"] for r in log], float)
    hold = (t >= HOLD[0]) & (t <= HOLD[1])
    dwell = (t >= DWELL[0]) & (t <= DWELL[1])
    hold_fn = fn[hold]
    hold_l2 = l2[hold]
    first_contact = float(t[l2][0]) if np.any(l2) else None
    last_contact = float(t[l2][-1]) if np.any(l2) else None
    contact_free = DEADLINE - last_contact if last_contact is not None else 0.0
    contact_target_error = float(np.max(np.linalg.norm(ee[hold] - CONTACT_TARGET, axis=1))) if np.any(hold) else float("inf")
    retreat_error = float(np.linalg.norm(np.array(final["ee"], float) - RETREAT_TARGET))
    base_error = float(np.linalg.norm(np.array(final["base_p"], float) - BASE_TARGET))
    clearance = float(final["min_wall_clearance_m"])
    contact_release = bool(
        last_contact is not None
        and contact_free >= NO_CONTACT
        and not bool(final["l2_contact"]) and not bool(final["l1_contact"]) and not bool(final["base_contact"])
    )
    # Contact point wall check, where the log exposes contact points.
    wall_ok = True
    wall_reason = "no contact points logged"
    for r in log:
        pts = r.get("contact_points_m") or []
        for p in pts:
            p = np.asarray(p, float)
            if len(p) >= 2 and not (0.449 <= float(p[1]) <= 0.451):
                wall_ok = False
                wall_reason = f"contact point y={float(p[1]):.6f} outside wall band"
    # Coulomb cone (magnitude only; direction is not in this log).
    cone_viol = []
    for i in range(len(log)):
        if l2[i] and fn[i] > 1e-9:
            if ft[i] > 0.5 * fn[i] + 1e-6:
                cone_viol.append(i)
    checks = {
        "CONTACT_TARGET_PASS": contact_target_error <= TOL_M,
        "CONTACT_ESTABLISHED": first_contact is not None,
        "HOLD_FORCE_PASS": bool(
            first_contact is not None and np.any(hold_l2)
            and float(np.nanmin(hold_fn)) >= 5.0
            and float(np.nanmax(hold_fn)) <= FORCE_SAFE
            and longest_run(l2[dwell], 0.0025) >= NO_CONTACT
        ),
        "FORCE_TRACKING_PASS": bool(
            np.any(hold)
            and np.all(np.abs(hold_fn - FORCE_TARGET) <= FORCE_TOL)
            and np.all(hold_l2)
        ),
        "CONTACT_RELEASE_PASS": contact_release,
        "RETREAT_TARGET_PASS": retreat_error <= TOL_M,
        "RETREAT_CLEARANCE_PASS": clearance >= CLEAR_TOL,
        "BASE_TARGET_PASS": base_error <= BASE_TOL,
        "SAFETY_PASS": bool(
            float(s["max_contact_force_N"]) <= FORCE_SAFE
            and float(np.max(att)) <= ATT_TOL
            and float(np.max(np.abs(qd))) <= QVEL_MAX
            and float(np.max(np.abs(tau))) <= TAU_MAX
            and float(np.max(np.abs(tau_app))) <= TAU_MAX
        ),
        "CONTACT_POINT_ON_WALL": bool(wall_ok),
        "NORMAL_FORCE_NONNEGATIVE": bool(np.all(fn[l2] >= 0.0)),
        "COULOMB_CONE": len(cone_viol) == 0,
    }
    friction_direction = "NOT_VERIFIABLE_FROM_LOG"
    full = all(checks.values()) and friction_direction != "NOT_VERIFIABLE_FROM_LOG"
    reasons = [k for k, v in checks.items() if not v]
    if friction_direction == "NOT_VERIFIABLE_FROM_LOG":
        reasons.append("FRICTION_DIRECTION_NOT_LOGGED")

    # Contact-end state and post-contact recovery diagnostics.
    contact_idx = np.where(l2)[0]
    if len(contact_idx):
        ci = int(contact_idx[-1])
        post = t > t[ci]
        post_rows = [log[i] for i in range(len(log)) if post[i]]
        post_att = np.array([r["base_att_deg"] for r in post_rows], float) if post_rows else np.array([])
        post_qd = np.array([np.max(np.abs(np.asarray(r["qd"], float))) for r in post_rows], float) if post_rows else np.array([])
        post_fn = np.array([r["sum_normal_force_N"] for r in post_rows], float) if post_rows else np.array([])
        contact_end = {
            "t_s": float(t[ci]),
            "com_vel_m_s": [float(x) for x in log[ci]["com_vel"]],
            "com_speed_m_s": float(np.linalg.norm(np.asarray(log[ci]["com_vel"], float))),
            "base_vel_m_s": [float(x) for x in log[ci]["base_v"]],
            "base_speed_m_s": float(np.linalg.norm(np.asarray(log[ci]["base_v"], float))),
            "base_omega_rad_s": [float(x) for x in log[ci]["base_omega"]],
            "base_omega_norm_rad_s": float(np.linalg.norm(np.asarray(log[ci]["base_omega"], float))),
            "ee_vel_m_s": [float(x) for x in log[ci]["ee_vel"]],
            "ee_speed_m_s": float(np.linalg.norm(np.asarray(log[ci]["ee_vel"], float))),
            "attitude_deg": float(log[ci]["base_att_deg"]),
            "min_wall_clearance_m": float(log[ci]["min_wall_clearance_m"]),
            "joint_qd_max_rad_s": float(np.max(np.abs(np.asarray(log[ci]["qd"], float)))),
            "tau_max_Nm": float(np.max(np.abs(np.asarray(log[ci]["tau_cmd"], float)))),
            "post_contact_att_max_deg": float(np.max(post_att)) if len(post_att) else None,
            "post_contact_qd_max_rad_s": float(np.max(post_qd)) if len(post_qd) else None,
            "post_contact_normal_force_max_N": float(np.max(post_fn)) if len(post_fn) else 0.0,
            "post_contact_no_contact": bool(not np.any(l2 & post) and not np.any(l1 & post) and not np.any(basec & post)),
            "remaining_time_s": float(DEADLINE - t[ci]),
        }
        recovery_ok = bool(
            contact_end["remaining_time_s"] >= NO_CONTACT
            and contact_end["post_contact_no_contact"]
            and contact_end["post_contact_att_max_deg"] is not None
            and contact_end["post_contact_att_max_deg"] <= ATT_TOL
            and contact_end["joint_qd_max_rad_s"] <= QVEL_MAX
            and contact_end["tau_max_Nm"] <= TAU_MAX
        )
    else:
        contact_end = {"t_s": None, "remaining_time_s": 0.0, "post_contact_no_contact": False}
        recovery_ok = False
    return {
        "label": label,
        "spec": spec,
        "first_contact_s": first_contact,
        "last_contact_s": last_contact,
        "contact_free_s": contact_free,
        "hold_samples": int(np.sum(hold)),
        "hold_force_mean_N": float(np.mean(hold_fn)) if np.any(hold) else None,
        "hold_force_min_N": float(np.min(hold_fn)) if np.any(hold) else None,
        "hold_force_max_N": float(np.max(hold_fn)) if np.any(hold) else None,
        "max_normal_force_N": float(s["max_contact_force_N"]),
        "max_attitude_deg": float(np.max(att)),
        "max_joint_velocity_rad_s": float(np.max(np.abs(qd))),
        "max_tau_cmd_Nm": float(np.max(np.abs(tau))),
        "max_tau_applied_Nm": float(np.max(np.abs(tau_app))),
        "contact_target_error_hold_m": contact_target_error,
        "retreat_error_m": retreat_error,
        "retreat_clearance_m": clearance,
        "base_error_m": base_error,
        "final_l2_contact": bool(final["l2_contact"]),
        "final_l1_contact": bool(final["l1_contact"]),
        "final_base_contact": bool(final["base_contact"]),
        "checks": checks,
        "friction_direction": friction_direction,
        "contact_end": contact_end,
        "recovery_check_pass": bool(recovery_ok),
        "FULL_TASK_PASS": bool(full),
        "failure_reasons": reasons,
        "full_replay": True,
    }


def main() -> None:
    # Cold-start parameter sweep around the existing baseline.  No random restart.
    specs = []
    for pen in (0.10, 0.20, 0.30):
        specs.append((f"C8_pen{pen:.2f}", dict(mode="A", force_des_N=8.0,
                      force_penetration_max_m=pen, force_kp_m_per_N=2e-4,
                      force_ki_m_per_N_s=5e-5, force_anti_windup=True,
                      retreat_mode="force_exit", force_exit_ramp_s=0.20,
                      arm_base_mode="actual")))
    for gain in (0.3, 0.5, 0.8):
        specs.append((f"C8_gain{gain:.1f}", dict(mode="A", force_des_N=8.0,
                      force_penetration_max_m=0.20, force_kp_m_per_N=2e-4,
                      force_ki_m_per_N_s=5e-5, force_anti_windup=True,
                      retreat_mode="force_exit", force_exit_ramp_s=0.20,
                      arm_base_mode="actual", force_base_gain=gain)))
    specs.append(("B8_current", dict(mode="A", force_des_N=8.0,
                  force_penetration_max_m=0.10, force_kp_m_per_N=5e-4,
                  force_ki_m_per_N_s=2e-4, force_anti_windup=False,
                  retreat_mode="legacy", arm_base_mode="command")))
    specs.append(("A8_position", dict(mode="A", force_des_N=None,
                  retreat_mode="legacy", arm_base_mode="command")))
    for f in (9.0, 10.0, 11.0, 12.0):
        specs.append((f"C{f:.0f}_default", dict(mode="A", force_des_N=f,
                      force_penetration_max_m=0.20, force_kp_m_per_N=2e-4,
                      force_ki_m_per_N_s=5e-5, force_anti_windup=True,
                      retreat_mode="force_exit", force_exit_ramp_s=0.20,
                      arm_base_mode="actual")))
    # A few independent initial joint offsets (small, within the task's start state tolerance).
    for dq in ((0.01, -0.01, 0.005), (-0.01, 0.01, -0.005)):
        specs.append((f"C8_qoff_{dq[0]:+.2f}", dict(mode="A", force_des_N=8.0,
                      force_penetration_max_m=0.20, force_kp_m_per_N=2e-4,
                      force_ki_m_per_N_s=5e-5, force_anti_windup=True,
                      retreat_mode="force_exit", force_exit_ramp_s=0.20,
                      arm_base_mode="actual", initial_q_offset=dq)))

    rows = []
    for label, sp in specs:
        sim_args = dict(
            mode="A", scenario="contact_safe",
            duration=DEADLINE, approach_speed=0.052, contact_variant="nominal",
            dt_phys=0.0025, collect_log=True,
            retreat_start_s=3.60, retreat_distance_m=0.03, retreat_ramp_s=0.50,
            base_retreat_distance_m=0.0,
        )
        sim_args.update(sp)
        s = new.simulate(**sim_args)
        rows.append(evaluate(s, label, sp))

    best = max(rows, key=lambda r: (
        int(r["checks"]["FORCE_TRACKING_PASS"]), int(r["checks"]["SAFETY_PASS"]),
        -abs((r["hold_force_mean_N"] or 0.0) - FORCE_TARGET), -r["max_attitude_deg"]))
    payload = {
        "stage": "P13.4",
        "certified": False,
        "px4_native_baseline": False,
        "model_sha256": sha(MODEL),
        "search_type": "PARAMETER_SWEEP_AROUND_EXISTING_BASELINE_NOT_GLOBAL_OPTIMIZATION",
        "gate_compliance": {
            "formal_p13_3_gate_satisfied": False,
            "status": "EXPLORATORY_CANDIDATE_REPLAY_ONLY",
            "reason": (
                "P13.3 did not construct a rigorous full-system outer approximation.  "
                "The strict point-mass 8-12 N bound is not a full-system necessary condition "
                "because the arm can move relative to the base.  Therefore this set is a "
                "diagnostic replay, not a formally gated P13.4 witness search."
            ),
        },
        "search_budget": {
            "candidates": len(rows),
            "flight_time_per_candidate_s": DEADLINE,
            "total_simulated_s": len(rows) * DEADLINE,
            "independent_random_seeds": 0,
            "cold_start_candidates": len(rows) - 4,
            "history_warm_start_candidates": 4,
            "warm_start_note": "C8/C10 default rows are the P12 historical baseline settings; the rest are parameter variants.",
            "full_forward_replays": len(rows),
        },
        "task_definition_frozen": {
            "contact_target_m": CONTACT_TARGET.tolist(), "force_target_N": FORCE_TARGET,
            "force_tol_N": FORCE_TOL, "hold_window_s": list(HOLD),
            "base_attitude_tol_deg": ATT_TOL, "base_position_tol_m": BASE_TOL,
            "deadline_s": DEADLINE, "no_contact_hold_s": NO_CONTACT,
            "retreat_target_m": RETREAT_TARGET.tolist(), "retreat_tol_m": TOL_M,
        },
        "rows": rows,
        "witness": {
            "found": bool(any(r["FULL_TASK_PASS"] for r in rows)),
            "best_label": best["label"],
            "best_status": "CANDIDATE_WITH_PARTIAL_METRICS" if not best["FULL_TASK_PASS"] else "FULL",
            "full_multibody_dynamic_witness": bool(any(r["FULL_TASK_PASS"] for r in rows)),
            "finer_dt_replay_performed": False,
            "finer_dt_reason": "no candidate passed all checks; no final candidate exists to replay at finer dt",
        },
        "failure_analysis": {
            "all_candidates_fail": not any(r["FULL_TASK_PASS"] for r in rows),
            "dominant_failures": sorted({x for r in rows for x in r["failure_reasons"]}),
            "friction_direction_note": "The current P12 log contains tangent magnitude but not signed tangential force or relative slip velocity; friction direction is therefore not certifiable from this search.",
        },
        "not_a_success_table": True,
        "conclusion": "EXPLORATORY_NO_WITNESS_NOT_A_FORMAL_P13_4_SEARCH",
    }
    (REPORTS / "P13_4_FULL_SEARCH.json").write_text(json.dumps(payload, indent=2), encoding="utf-8")
    lines = ["# P13.4 完整多体动态见证搜索（探索性）", "",
             "**门控状态：`EXPLORATORY_CANDIDATE_REPLAY_ONLY`。** P13.3 没有严格的完整系统外近似，点质量界不是完整系统必要条件；这些回放不能当作通过必要条件初筛后的正式搜索。", "",
             "**这不是全局优化，也不是“成功率”表；只记录有限候选和失败原因。**", "",
             "| 候选 | hold均值 N | hold min/max N | 姿态max° | 力跟踪 | 安全 | 接触目标 | 撤离 | 结论 |",
             "|---|---:|---:|---:|---|---|---|---|---|"]
    for r in rows:
        lines.append(f"| {r['label']} | {r['hold_force_mean_N'] if r['hold_force_mean_N'] is not None else 'nan'} | "
                     f"{r['hold_force_min_N'] if r['hold_force_min_N'] is not None else 'nan'}/"
                     f"{r['hold_force_max_N'] if r['hold_force_max_N'] is not None else 'nan'} | "
                     f"{r['max_attitude_deg']:.3f} | {r['checks']['FORCE_TRACKING_PASS']} | "
                     f"{r['checks']['SAFETY_PASS']} | {r['checks']['CONTACT_TARGET_PASS']} | "
                     f"{r['checks']['CONTACT_RELEASE_PASS']} | "
                     f"{'FULL' if r['FULL_TASK_PASS'] else ','.join(r['failure_reasons'][:3])} |")
    lines += ["", "## 关键点", "",
              f"- 共 {len(rows)} 个候选，全部完整 4.2 s 前向回放；没有任何候选通过全部检查。",
              "- 门控未严格满足：P13.3 的完整系统外近似缺失，因此本表是探索性回放，不是正式见证搜索。",
              "- 失败集合包含力跟踪、姿态/安全、基座位置、撤离/无接触等，详见 JSON。",
              "- 日志只有切向力模长，没有带符号摩擦方向和相对滑移速度；即使其他数值全过，也不能在本日志上认证摩擦方向。",
              "- 没有最终候选，因此未做更细时间步回放；这不是省略，而是没有可回放的候选。",
              "- 搜索为围绕既有基线的参数扫描，不是多起点全局优化，不能据此宣称完整任务物理不可行。"]
    (REPORTS / "P13_4_FULL_SEARCH.md").write_text("\n".join(lines), encoding="utf-8")
    print(json.dumps({"witness_found": payload["witness"]["found"],
                      "best": best["label"], "best_reasons": best["failure_reasons"]}, indent=2))


if __name__ == "__main__":
    main()
