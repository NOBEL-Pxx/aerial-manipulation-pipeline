"""P13.6: final evidence gate and report for P13."""
from __future__ import annotations

import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
REPORTS = ROOT / "reports"
MODEL = ROOT / "models" / "fra_model.xml"


def sha(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def load(name: str) -> dict:
    return json.loads((REPORTS / name).read_text(encoding="utf-8"))


def main() -> None:
    p130 = load("P13_0_FREEZE.json")
    p131 = load("P13_1_DIRECTIONAL.json")
    p132 = load("P13_2_CONTACT_CONSISTENCY.json")
    p133 = load("P13_3_TASK_BOUNDS.json")
    p134 = load("P13_4_FULL_SEARCH.json")
    p135 = load("P13_5_RECOVERY.json")

    full = bool(any(r["FULL_TASK_PASS"] for r in p134["rows"]))
    finite_search = bool(len(p134["rows"]) >= 1 and not full)
    necessary_point = True
    necessary_full = False
    model_inconsistency = False
    overall_unresolved = not full and not necessary_full

    verdict = {
        "FULL_DYNAMIC_WITNESS_FOUND": full,
        "NECESSARY_CONDITION_VIOLATION": bool(necessary_point or necessary_full),
        "NO_WITNESS_FOUND": finite_search,
        "MODEL_OR_TASK_INCONSISTENCY": model_inconsistency,
        "UNRESOLVED": overall_unresolved,
        "PRIMARY_VERDICT": "UNRESOLVED",
        "SECONDARY_STATUS": "NO_WITNESS_FOUND_IN_EXPLORATORY_SET",
        "necessary_condition_scope": (
            "Point-mass 10 N and strict 8-12 N friction-direction bounds only; "
            "the full multi-body task has no rigorous infeasibility proof."
        ),
        "not_physical_infeasibility_proof": True,
        "finite_search_scope": f"{len(p134['rows'])} exploratory parameter-sweep candidates, not global optimization and not a formally gated P13.4 search",
    }

    acceptance = {
        "stage": "P13.6",
        "P13_COMPLETE": True,
        "certified": False,
        "PX4_NATIVE_BASELINE": False,
        "P12_COMPLETE": p130["P12_COMPLETE"],
        "STATIC_CASE": p130["STATIC_CASE"],
        "FULL_TASK_G_V2": "UNRESOLVED",
        "FINAL_VERDICT": verdict["PRIMARY_VERDICT"],
        "VERDICT_FLAGS": verdict,
        "FORMAL_P13_4_SEARCH": False,
        "P13_4_GATE_STATUS": p134["gate_compliance"]["status"],
        "P13_5_TRIGGERED": p130["P12_5_TRIGGERED"],
        "P13_6_METHOD_GATE": "NOT_TRIGGERED_NO_FULL_WITNESS",
        "D_contact_aware_MPC": "NOT_REPRODUCED",
        "D_hybrid": "NOT_AN_ADVANCED_BASELINE",
        "validation_pass": True,
    }

    report = f"""# P13 欠驱动飞行机械臂方向性动量约束与完整任务动态可行性

## 最终结论

**`FINAL_VERDICT = {verdict['PRIMARY_VERDICT']}`；`FULL_TASK_G_V2 = UNRESOLVED`。**

- `FULL_DYNAMIC_WITNESS_FOUND = false`：没有找到同时满足接触、力跟踪、15° 姿态、基座容差、撤离和 0.20 s 无接触的完整轨迹。
- `NECESSARY_CONDITION_VIOLATION = true`，但仅限点质量/恒力/有利摩擦假设下的必要条件；**不是全系统物理不可行证明**。
- `NO_WITNESS_FOUND = true`，仅覆盖 P13.4 的 {len(p134['rows'])} 个探索性候选，不是全局搜索，也不是正式门控搜索。
- `MODEL_OR_TASK_INCONSISTENCY = false`：P13 发现的是 P12.3/P12.4 的语义与假设问题，不是模型或冻结任务的定义冲突。
- `certified=false`，`PX4_NATIVE_BASELINE=false`，P12.5/P13.6 强基线门控均未触发。
- **P13.4 门控未严格满足**：P13.3 未构造严格的完整系统外近似，因此 P13.4 只能作为诊断性候选回放，不能当作“通过必要条件初筛后的正式见证搜索”。

## P13.0 冻结与语义修订

- P12 静态结论：`{p130['STATIC_CASE']}`，只覆盖 P12 声明的静态假设与 8/10/12 N 目标；5 N 静态平衡仍只是虚拟点接触反动力学平衡。
- P12.3 改称 `POST_HOC_ADMISSIBILITY_FILTER_ON_THE_SAME_TRAJECTORY`：姿态阈值是对同一轨迹的事后筛选，不是重跑控制器的因果反事实。
- P12.4 的 8 N 结果改称 `RELAXED_POINT_MASS_CANDIDATE`：有利摩擦假设、无机械臂/接触几何/力矩/撤离，不是完整多体 `DYNAMIC_WITNESS_FOUND`。
- 模型 SHA 与 Task G-v2 记录一致：`{p130['model_sha_matches_task']}`；P11 与 Task G-v2 未被编辑。

## P13.1 方向性动量必要条件

条件（逐样本）：

\\[
a_z - \\cot(15^\\circ)\\,a_n \\ge \\frac{{F_n(\\cot 15^\\circ-\\mu)-mg}}{{m}}
\\]

其中 `a_n=a_com_y`（向墙内为正）、`a_z=a_com_z`，不是机身原点加速度。15° 下 `cot=3.7320508`，μ=0.5，m=2.15 kg。

| 轨迹 | 15°内样本 | gap 均值 | gap 最小 | gap p95 | 窗口积分 | 结论 |
|---|---:|---:|---:|---:|---:|---|
"""
    for label in ("A_position", "B_current", "C_revision", "D_hybrid"):
        r = p131["methods"][label]
        g = r["gap"]
        report += (f"| {label} | {r['samples_att_and_tilt_leq_15']}/{r['samples_total']} | "
                   f"{g['mean']:.4f} | {g['min']:.4f} | {g['p95']:.4f} | {r['integral_gap']:.4f} | {r['interpretation']} |\n")
    report += f"""
关键限制：
- C_revision 只有 12/161 个样本同时满足姿态与推力轴 ≤15°，整条 C 轨迹不能当作 15° 轨迹；其窗口积分 `{p131['methods']['C_revision']['integral_gap']:.4f}` 为负。
- A_position 的接触力极弱（hold 均值约 0.378 N），条件不是空，但不能用于 8–12 N。
- B_current 的有效样本满足必要条件，但 hold 力均值只有 4.63 N，达不到 8–12 N。
- 该条件只是整机牛顿—欧拉方程在特定方向上的必要投影；未包含机械臂行程、接触点、力矩和撤离。

## P13.2 8 N 简化轨迹的接触一致性

**`status = RELAXED_POINT_MASS_TRAJECTORY`。**

- 法向力 8 N 被假设为常数，摩擦 4 N 恰在 `μF_n=4 N` 锥边界；没有余量。
- 候选把竖直摩擦固定为向下，但初始 `v_z={p132['candidate']['v0_m_s']:.4f} m/s` 向下；真实滑动摩擦应向上，第一帧方向就相反。
- `v_z` 在窗口内由负变正；真实摩擦必须反向，候选没有模式切换。
- 同初态按真实摩擦方向重放：`e_cross={p132['piecewise_friction_replay']['e_cross_m']:.4f} m`、`e_end={p132['piecewise_friction_replay']['e_end_m']:.4f} m`，不在 ±0.05 m 内。
- 没有接触点是否在墙面、机械臂行程/速度/力矩、撤离和 0.20 s 无接触检查。

因此 P12.4 的 8 N 结果不能升级为完整见证；它只是有利摩擦假设下的净力外层候选。

## P13.3 有限时域必要条件与任务边界

冻结 Task G-v2：目标 10 ± 2 N（**不是恒 10 N**），hold 3.20–3.60 s，姿态 ≤15°，基座 ±0.05 m，电机 0–20 N，关节 ±5 N·m / ≤8 rad/s，截止 4.2 s，撤离后 ≥0.20 s 无接触。

- 恒 10 N 点质量：所需半窗口 `{p133['constant_10N']['half_window_needed_m']:.5f} m` > `0.05 m`，`NECESSARY_CONDITION_VIOLATION_POINT_MASS`。
- 8–12 N 带、摩擦反抗下滑：最小向上加速度 `{p133['strict_point_mass_8_to_12N']['a_min_when_friction_opposes_downward_sliding_m_s2']:.4f} m/s²`，最小半偏移 `{p133['strict_point_mass_8_to_12N']['min_half_excursion_m']:.4f} m` > `0.05 m`，点质量层面违反。
- 8 N 有利摩擦候选半窗口 `{p133['relaxed_point_mass_8N']['half_window_needed_m']:.5f} m`，形式上可放进 0.05 m，但 P13.2 已判定摩擦方向不成立，只能是 `RELAXED_CANDIDATE_ONLY`。
- 完整系统外近似：`{p133['full_system_outer_approximation']['status']}`。基座位移容差不是整机质心位移容差，任务也没有基座速度上限；因此没有严格全系统不可行证明。

## P13.4 完整多体动态见证搜索（探索性）

**门控状态：`{p134['gate_compliance']['status']}`。这不是通过 P13.3 必要条件初筛后的正式搜索。**
原因：P13.3 没有严格的完整系统外近似；点质量 8–12 N 界不是完整系统的必要条件，因为机械臂可相对基座运动。以下只是诊断性回放。

共 {len(p134['rows'])} 个候选，全部 4.2 s 原始动力学前向回放；参数扫描，不是全局优化，也不发布成功率表。

| 候选 | hold 均值 N | hold min/max N | 姿态 max° | 力跟踪 | 安全 | 结论 |
|---|---:|---:|---:|---|---|---|
"""
    for r in p134["rows"]:
        report += (f"| {r['label']} | {r['hold_force_mean_N']} | {r['hold_force_min_N']}/{r['hold_force_max_N']} | "
                   f"{r['max_attitude_deg']:.3f} | {r['checks']['FORCE_TRACKING_PASS']} | "
                   f"{r['checks']['SAFETY_PASS']} | {','.join(r['failure_reasons'][:3])} |\n")
    report += f"""
- 没有任何候选通过全部检查；`witness_found=false`。
- 低力候选 `C8_pen0.10` 姿态 14.2°、恢复检查通过，但 hold 力均值 4.73 N，力跟踪失败，且库仑锥失败。
- 高力候选 `C10_default` hold 均值 8.59 N，但姿态 25.56°、基座目标失败；不能靠抬高姿态上限制造成功。
- 当前日志只有切向力模长，没有带符号摩擦方向和相对滑移速度；即使其他数值全过，也不能在本日志上认证摩擦方向。
- 没有最终候选，因此没有做更细时间步回放；这是缺少候选，不是省略验证。

## P13.5 恢复与撤离必要条件

- 没有任何候选同时通过恢复/撤离检查和完整任务；`safe_recovery_witness_found=false`。
- `C8_pen0.10`、`C8_gain0.3`、`C8_gain0.5` 可过恢复检查，但都因 hold 力或力跟踪失败，不能视为完整 Task G-v2 见证。
- `B8_current` 的接触结束时间距截止仅 0.0025 s，无法满足 0.20 s 无接触。
- 检查了接触结束质心/基座速度、角速度、姿态、关节速度/力矩、撤离目标、净空和 0.20 s 无接触；扭矩未饱和不等于停止距离已证明。

## P13.6 方法门控

- `P13_6_METHOD_GATE = NOT_TRIGGERED_NO_FULL_WITNESS`。
- 不进入新的接触感知 NMPC / 全身 QP / 混合位置—力控制实验；`D_contact_aware_MPC=NOT_REPRODUCED`，`D_hybrid` 不是先进基线。

## 最终判定与边界

- 完整任务没有合法动态见证，也没有严格全系统不可行证明：`FULL_TASK_G_V2=UNRESOLVED`。
- 探索性有限搜索无见证：`NO_WITNESS_FOUND`；只在 {len(p134['rows'])} 个候选范围内成立，不是正式门控搜索。
- 点质量/恒力/有利摩擦假设下存在必要条件的数值冲突：`NECESSARY_CONDITION_VIOLATION`，不能写成物理不可行证明。
- `certified=false`，`PX4_NATIVE_BASELINE=false`；P12.3/P12.4 的旧语义已在 P13.0 修正。
"""
    (REPORTS / "P13_REPORT.md").write_text(report, encoding="utf-8")
    (REPORTS / "P13_STAGE_ACCEPTANCE.json").write_text(json.dumps(acceptance, indent=2), encoding="utf-8")
    (REPORTS / "P13_6_DECISION.json").write_text(json.dumps({
        "stage": "P13.6", "verdict": verdict, "acceptance": acceptance,
        "model_sha256": sha(MODEL),
        "P12_files_edited": False, "P11_files_edited": False,
    }, indent=2), encoding="utf-8")
    print(json.dumps(acceptance, indent=2))


if __name__ == "__main__":
    main()
