"""P9.0: freeze P8 conclusions and audit witness semantics / thresholds.

No P8 file is modified. This script only reads P8 summaries and re-runs one
labelled C2 trajectory to expose actual joint speed, saturation and hard
constraint violations.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np

import p7_core as pc
import p9_check as ck

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "reports"


def load(name: str) -> dict:
    return json.loads((OUT / name).read_text(encoding="utf-8"))


def main() -> None:
    p85 = load("P8_5_WITNESS_SEARCH.json")
    p82 = load("P8_2_ABLATION.json")
    p81 = load("P8_1_INITIAL_CONTINUITY.json")
    p86 = load("P8_6_CONTACT_RECOUNT.json")

    # Re-run the labelled original C2 mode C with the current (default-zero P9
    # additions) source to obtain actual joint speed and a full-allocator check.
    s = pc.simulate("C", "fast_arm", duration=3.0, arm_mass_kg=0.55,
                    joint_freq_hz=2.0, phase=4.19, ref_mode="original")
    checker = ck.check_log(s["_log"], contact_task=False, stride=4)

    p2 = p85["problem2_replay"]
    cand = p2["candidate"]
    duration = 3.0
    cycles = float(cand["freq_hz"]) * duration
    original_cycles = 2.0 * duration

    payload = {
        "stage": "P9.0",
        "certified": False,
        "PX4_NATIVE_BASELINE": False,
        "p8_files_modified": False,
        "witness_states": {
            "ORIGINAL_2HZ_REFERENCE_WITNESS": {
                "exists": False,
                "basis": "P8.5 problem1 NO_WITNESS_FOUND; P9.4 re-search pending",
                "task": "2.0 Hz, 3.0 s, 6 cycles, phase 4.19, unchanged reference",
            },
            "TIME_RELAXED_TASK_WITNESS": {
                "exists": False,
                "reason": "P8.5 0.5 Hz candidate ran only 3.0 s = 1.5 cycles, not the 6 cycles of the original task; cycle count/path coverage changed",
                "if_cycle_preserved": "requires 12.0 s at 0.5 Hz and still meeting same tolerances",
            },
            "SAME_TASK_DEADLINE_WITNESS": {
                "exists": False,
                "reason": "no 2.0 Hz, 3.0 s, 6-cycle candidate passes task error and 15 deg hard attitude",
            },
        },
        "p8_5_semantics_audit": {
            "candidate": cand,
            "candidate_duration_s": duration,
            "candidate_freq_hz": cand["freq_hz"],
            "candidate_cycles": cycles,
            "original_freq_hz": 2.0,
            "original_cycles": original_cycles,
            "cycle_count_changed": bool(abs(cycles - original_cycles) > 1e-9),
            "phase_shift_rad": cand["phase_shift"],
            "classification": "TASK_ALTERED_DEMO_NOT_A_WITNESS_FOR_TASK_R",
            "note": "It cannot be used as TIME_RELAXED_TASK_WITNESS until it preserves the task path/cycle count and only extends the deadline.",
        },
        "threshold_audit": {
            "flight_stable_advisory_deg": 10.0,
            "task_hard_attitude_deg": 15.0,
            "c1_original": {
                "task_success": True,
                "max_attitude_deg": 10.812,
                "flight_stable": False,
                "interpretation": "task-level success is not a complete 10 deg safety witness",
            },
            "c2_hard_attitude_margin_deg": 15.0 - float(s["max_base_attitude_deg"]),
            "joint_qvel_hard_rad_s": 8.0,
            "c2_actual_max_joint_velocity_rad_s": float(s["max_joint_velocity_rad_s"]),
            "c2_qvel_hard_margin_rad_s": 8.0 - float(s["max_joint_velocity_rad_s"]),
            "c2_first_qvel_exceed_s": s["first_events_s"].get("first_qvel_exceed"),
            "rotor_dynamic_audit": {
                "first_order_tau_s": 0.035,
                "full_first_motor_sat_s": p81["conditions"][1]["protocols"][0]["runs"][2]["first_events_s"].get("first_motor_sat"),
                "full_cmd_actual_lag_max_N": checker["worst"].get("motor_command_lag_N", {}).get("value"),
                "full_alloc_residual_from_p8": p82["configs"][0]["dts"][0].get("max_alloc_residual"),
                "p9_alloc_qp_residual": checker["max_alloc_qp_residual"],
                "p9_alloc_qp_first_nonzero_s": checker["first_violations_s"].get("first_alloc_nonzero"),
            },
            "hard_safety_audit": {
                "base_y_max_m": 0.30,
                "wall_clearance_min_m": 0.005,
                "contact_force_max_N": 30.0,
                "p8_6_legacy_counts": p86.get("P7_legacy_counts_unchanged"),
                "p8_6_sustained_effective": p86.get("counts", {}).get("P8_6_SUSTAINED_EFFECTIVE_CONTACT"),
            },
        },
        "c2_checker": checker,
        "interpretation": (
            "P9.0 does not upgrade P8.5. The 0.5 Hz candidate is a task-altered demo; "
            "the original 2 Hz task has no witness and no infeasibility proof."
        ),
    }
    (OUT / "P9_0_SEMANTIC_AUDIT.json").write_text(
        json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")

    md = f"""# P9.0｜冻结 P8 与见证语义修订

**未修改任何 P8 原始文件。** `certified=false`；`PX4_NATIVE_BASELINE=false`。

## 三类见证

| 状态 | 是否存在 | 依据 |
|---|---|---|
| `ORIGINAL_2HZ_REFERENCE_WITNESS` | 否 | P8.5 问题一 `NO_WITNESS_FOUND` |
| `TIME_RELAXED_TASK_WITNESS` | 否 | P8.5 的 0.5 Hz 候选只跑了 3.0 s = **1.5 周期**，原任务是 6 周期；不是同一路径覆盖 |
| `SAME_TASK_DEADLINE_WITNESS` | 否 | 2.0 Hz、3.0 s、6 周期下没有同时满足任务误差和 15° 硬姿态的解 |

## 关键修正：P8.5 的 0.5 Hz 不能算“只放宽时间”

P8.5 候选：`freq_hz={cand['freq_hz']}`，`duration=3.0 s`，周期数 **{cycles:.2f}**；原任务 `2.0 Hz × 3.0 s = {original_cycles:.0f}` 周期。它同时改变了频率、周期数和路径覆盖。  
因此分类为 `TASK_ALTERED_DEMO_NOT_A_WITNESS_FOR_TASK_R`，不能计入 `TIME_RELAXED_TASK_WITNESS`。

若要成为“只放宽完成时间”的见证，至少应在 `0.5 Hz` 下运行 `12.0 s`，保持 6 个周期、同幅值、同基座目标、同任务容差；这正是 P9.3 的 B 组要补的。

## 阈值审计

- `10°` 是 `flight_stable` 的顾问性阈值；`15°` 是 P7/P8 的 `task_success` 硬姿态阈值。C1 原始 A/B/C 任务成功但姿态 `10.1–10.8°`，**不是完整 10° 安全见证**。
- C2 实际最大关节速度 **{s['max_joint_velocity_rad_s']:.3f} rad/s**，超过 8 rad/s 硬限 **{8.0 - s['max_joint_velocity_rad_s']:.3f} rad/s**；首次超速 `{s['first_events_s'].get('first_qvel_exceed')} s`。控制器只有软制动，不能把“参考速度未超 8”当成实际速度约束满足。
- 旋翼一阶动态 `tau=0.035 s`；full 配置首次电机饱和 `{p81['conditions'][1]['protocols'][0]['runs'][2]['first_events_s'].get('first_motor_sat')} s`；命令-实际最大滞后 `{checker['worst'].get('motor_command_lag_N', {}).get('value'):.2f} N`。
- 完整分配 QP 残差（归一化）最大 **{checker['max_alloc_qp_residual']:.3f}**，首次非零 `{checker['first_violations_s'].get('first_alloc_nonzero')} s`；不能仅用“总推力/力矩标量”替代。
- P8.6 旧计数 `{p86.get('legacy_counts')}` 保留；持续有效接触 `{p86.get('P8_6_SUSTAINED_EFFECTIVE_CONTACT')}` 不变。
"""
    (OUT / "P9_0_SEMANTIC_AUDIT.md").write_text(md, encoding="utf-8")
    print(json.dumps({"cycles": cycles, "max_qvel": s["max_joint_velocity_rad_s"],
                      "max_alloc": checker["max_alloc_qp_residual"]}, ensure_ascii=False))


if __name__ == "__main__":
    main()
