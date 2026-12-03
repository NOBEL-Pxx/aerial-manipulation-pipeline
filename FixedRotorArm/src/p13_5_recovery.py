"""P13.5: post-contact recovery / retreat necessary checks on P13.4 candidates."""
from __future__ import annotations

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
REPORTS = ROOT / "reports"
ATT_TOL = 15.0
QVEL = 8.0
TAU = 5.0
NO_CONTACT = 0.20
BASE_TOL = 0.05
RETREAT_TOL = 0.02
CLEAR = 0.02


def main() -> None:
    p = json.loads((REPORTS / "P13_4_FULL_SEARCH.json").read_text(encoding="utf-8"))
    rows = []
    for r in p["rows"]:
        ce = r["contact_end"]
        if ce.get("t_s") is None:
            rows.append({
                "label": r["label"], "status": "NO_CONTACT",
                "safe_recovery_possible": False,
                "reason": "no contact established; retreat/recovery not meaningful",
            })
            continue
        att_margin = ATT_TOL - ce["post_contact_att_max_deg"] if ce["post_contact_att_max_deg"] is not None else None
        qd_margin = QVEL - ce["joint_qd_max_rad_s"]
        tau_margin = TAU - ce["tau_max_Nm"]
        checks = {
            "CONTACT_ENDS_EARLY_ENOUGH": bool(ce["remaining_time_s"] >= NO_CONTACT),
            "NO_CONTACT_AFTER_RELEASE": bool(ce["post_contact_no_contact"]),
            "ATTITUDE_RECOVERY": bool(ce["post_contact_att_max_deg"] is not None and ce["post_contact_att_max_deg"] <= ATT_TOL),
            "JOINT_SPEED_BRAKING_MARGIN": bool(ce["joint_qd_max_rad_s"] <= QVEL),
            "JOINT_TORQUE_BRAKING_MARGIN": bool(ce["tau_max_Nm"] <= TAU),
            "RETREAT_TARGET": bool(r["retreat_error_m"] <= RETREAT_TOL),
            "RETREAT_CLEARANCE": bool(r["retreat_clearance_m"] >= CLEAR),
            "BASE_TARGET": bool(r["base_error_m"] <= BASE_TOL),
        }
        rows.append({
            "label": r["label"],
            "status": "RECOVERY_CHECKS_PASS" if all(checks.values()) else "RECOVERY_CHECKS_FAIL",
            "contact_end_s": ce["t_s"],
            "remaining_time_s": ce["remaining_time_s"],
            "contact_end_com_speed_m_s": ce["com_speed_m_s"],
            "contact_end_base_speed_m_s": ce["base_speed_m_s"],
            "contact_end_base_omega_norm_rad_s": ce["base_omega_norm_rad_s"],
            "contact_end_ee_speed_m_s": ce["ee_speed_m_s"],
            "contact_end_attitude_deg": ce["attitude_deg"],
            "contact_end_joint_qd_max_rad_s": ce["joint_qd_max_rad_s"],
            "contact_end_tau_max_Nm": ce["tau_max_Nm"],
            "post_contact_att_max_deg": ce["post_contact_att_max_deg"],
            "post_contact_qd_max_rad_s": ce["post_contact_qd_max_rad_s"],
            "post_contact_normal_force_max_N": ce["post_contact_normal_force_max_N"],
            "post_contact_no_contact": ce["post_contact_no_contact"],
            "attitude_margin_deg": att_margin,
            "qvel_margin_rad_s": qd_margin,
            "tau_margin_Nm": tau_margin,
            "retreat_error_m": r["retreat_error_m"],
            "retreat_clearance_m": r["retreat_clearance_m"],
            "base_error_m": r["base_error_m"],
            "checks": checks,
            "safe_recovery_possible": bool(all(checks.values())),
            "full_task_pass": bool(r["FULL_TASK_PASS"]),
        })

    any_recovery = any(x.get("safe_recovery_possible", False) for x in rows)
    payload = {
        "stage": "P13.5",
        "certified": False,
        "px4_native_baseline": False,
        "source": "P13_4_FULL_SEARCH.json",
        "checks": {
            "remaining_time_s": NO_CONTACT,
            "contact_free_s": NO_CONTACT,
            "attitude_deg": ATT_TOL,
            "qvel_rad_s": QVEL,
            "tau_Nm": TAU,
            "base_tol_m": BASE_TOL,
            "retreat_tol_m": RETREAT_TOL,
            "clearance_m": CLEAR,
        },
        "rows": rows,
        "summary": {
            "safe_recovery_witness_found": bool(any_recovery and any(x.get("full_task_pass") for x in rows)),
            "any_recovery_checks_pass": bool(any_recovery),
            "full_task_witness_found": bool(any(x.get("full_task_pass") for x in rows)),
            "status": "NO_SAFE_RECOVERY_WITH_FULL_TASK" if not any_recovery else "RECOVERY_CHECKS_ONLY_NO_FULL_TASK",
        },
        "limitations": [
            "The log gives qvel/tau margins at contact end and post-contact attitude, but not an explicit actuator braking experiment; torque margin is not proof of stopping distance.",
            "The post-contact check uses the final 4.2 s record; it does not extend beyond the task deadline.",
            "No candidate reached the full task; therefore no safe-recovery witness exists in this finite set.",
        ],
    }
    (REPORTS / "P13_5_RECOVERY.json").write_text(json.dumps(payload, indent=2), encoding="utf-8")
    lines = ["# P13.5 恢复与撤离必要条件", "",
             "| 候选 | 接触结束 s | 剩余 s | 结束 COM 速度 | 结束姿态° | 撤离后姿态 max° | 无接触 | 恢复检查 |",
             "|---|---:|---:|---:|---:|---:|---|---|"]
    for x in rows:
        if x["status"] == "NO_CONTACT":
            lines.append(f"| {x['label']} | - | - | - | - | - | - | NO_CONTACT |")
        else:
            lines.append(f"| {x['label']} | {x['contact_end_s']:.3f} | {x['remaining_time_s']:.3f} | "
                         f"{x['contact_end_com_speed_m_s']:.3f} | {x['contact_end_attitude_deg']:.3f} | "
                         f"{x['post_contact_att_max_deg'] if x['post_contact_att_max_deg'] is not None else 'nan'} | "
                         f"{x['post_contact_no_contact']} | {x['status']} |")
    lines += ["", "## 结论", "",
              "- 没有任何候选同时通过全部恢复/撤离检查并完成完整任务；`safe_recovery_witness_found=false`。",
              "- 短时达到较高力不等于可安全撤离：接触结束速度、姿态余量、关节制动和 0.20 s 无接触必须同时满足。",
              "- 本检查只给出必要指标和日志可见的裕度，没有独立的执行器制动实验，不能把扭矩未饱和当作停止距离证明。"]
    (REPORTS / "P13_5_RECOVERY.md").write_text("\n".join(lines), encoding="utf-8")
    print(json.dumps(payload["summary"], indent=2))


if __name__ == "__main__":
    main()
