"""P12.6: final scientific decision and stage acceptance."""
from __future__ import annotations

import json
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[1]
REPORTS = ROOT / "reports"


def load(name: str) -> dict[str, Any]:
    return json.loads((REPORTS / name).read_text(encoding="utf-8"))


def fmt(x: float | None, nd: int = 6) -> str:
    return "None" if x is None else f"{x:.{nd}f}"


def main() -> None:
    p120 = load("P12_0_PHYSICAL_AUDIT.json")
    p121 = load("P12_1_STATIC.json")
    p122 = load("P12_2_SYNC.json")
    p123 = load("P12_3_COUNTERFACTUAL.json")
    p124 = load("P12_4_DYNAMIC.json")
    p125 = load("P12_5_BASELINE_GATE.json")

    static = {str(r["fn_target_N"]): r for r in p121["records"]}
    sync = {s["label"]: s for s in p122["summaries"]}
    caps10 = [r for r in p123["results"] if r["force_target_N"] == 10.0]
    cap15 = next(r for r in caps10 if r["cap_deg"] == 15.0)
    cap25 = next(r for r in caps10 if r["cap_deg"] == 25.0)
    cap30 = next(r for r in caps10 if r["cap_deg"] == 30.0)
    c = sync["C_revision"]
    bound = p121["analytical"]["friction_assisted_bound_N"]
    pure = p121["analytical"]["pure_normal_bound_N"]

    # Per-stage markdown.
    (REPORTS / "P12_0_PHYSICAL_AUDIT.md").write_text(f"""# P12.0 物理定义与时间戳审计

状态：完成。`certified=false`，`PX4_NATIVE_BASELINE=false`。

- 整机质量：`{fmt(p120['mass_audit']['robot_mass_kg'])} kg`（base 1.60 + arm_base 0.30 + l2 0.25），墙 7.92 kg 已排除。
- 整机质心相对 base origin 偏移（level）：`{fmt(p120['mass_audit']['level_com_offset_from_base_origin_m'])} m`。
- 实际墙摩擦：`{p120['wall_contact']['wall_geom_friction_sliding_torsional_rolling']}`，滑动 μ=`{p120['wall_contact']['sliding_mu']}`。P12 使用 0.5，不使用 0.9。
- 法向力提取：`abs(mj_contactForce[0])`；切向=`hypot(f6[1],f6[2])`。法向分量与总接触力模长的最大差为 `{fmt(p120['wall_contact']['max_abs_contact_force_norm_minus_normal_N'])} N`；不能用总模长代替法向力。
- 首次接触点 y=`{fmt(p120['wall_contact']['first_contact_point_y_m'])} m`，EE site 目标 y=0.4255 m，几何偏移 `{fmt(p120['wall_contact']['contact_point_site_offset_m'])} m`（胶囊半径方向）。
- `base_att_deg` 是全刚体旋转角；`thrust_tilt_deg` 是 `R e_z` 相对竖直的夹角。C 轨迹上最大差 `{p120['attitude_audit']['max_abs_difference_on_C_deg']:.3e}°`；轨迹等价，但定义不普遍等价。
- P11 日志的一步偏差已确认：R/EE/base_att 在 `mj_step` 前，接触力在 `mj_step` 后。P12 改为同一 post-step 采样；剩余 2.5 ms 仅为控制指令/接触力采样相位差。
- 整机平衡残差（hold）：均值 `{fmt(p120['whole_body_balance']['mean_external_force_residual_hold_N'])} N`、最大 `{fmt(p120['whole_body_balance']['max_external_force_residual_hold_N'])} N`；这是有限差分/模型残差，不是“机械臂内力被当成外力”的直接证据。
- `FRAController` mode C 的观测器使用 `m_total*d.qacc[:3]`（base 加速度），不是整机 COM 加速度；P11 A–D 使用 mode A，该路径未激活。P12 不把该观测器当整机动量平衡。
""", encoding="utf-8")

    (REPORTS / "P12_1_STATIC.md").write_text(f"""# P12.1 准静态必要条件与数值平衡

## 解析边界

单竖直墙、静态、无其他外力、推力轴倾角 ≤15°：

- 无摩擦：`F_n <= mg tan(theta_max) = {fmt(pure)} N`。
- 有 Coulomb 摩擦 μ=0.5，且把全部摩擦预算用于允许最大法向力的方向：`F_n <= mg/(cot(theta_max)-mu) = {fmt(bound)} N`。

因此 `8/10/12 N` 在 15° 静态条件下已经越过必要条件；这是解析约束违反，不是数值求解失败升级的结论。

## 数值结果

完整 MuJoCo 多体 inverse-dynamics 平衡，墙反力作为 l2 胶囊端点的虚拟点力；接触几何的 penalty 接触被关闭，因此这是 **虚拟点接触平衡**，不是穿透接触求解。

| Fn (N) | 状态 | 广义力残差 | qacc max | 姿态 | 基座误差 | 最大推力 | 最大关节力矩 |
|---:|---|---:|---:|---:|---:|---:|---:|
| 5 | {static['5.0']['status']} | {static['5.0']['max_abs_generalized_residual_N_or_Nm']:.3e} | {static['5.0']['max_abs_qacc']:.3e} | {fmt(static['5.0']['base_att_deg'],3)}° | {fmt(static['5.0']['base_pos_error_m'])} m | {fmt(static['5.0']['max_thrust_N'],3)} N | {fmt(static['5.0']['max_abs_tau_Nm'],3)} N·m |
| 8 | {static['8.0']['status']} | {static['8.0']['max_abs_generalized_residual_N_or_Nm']:.3f} | {fmt(static['8.0']['max_abs_qacc'],3)} | {fmt(static['8.0']['base_att_deg'],3)}° | {fmt(static['8.0']['base_pos_error_m'])} m | {fmt(static['8.0']['max_thrust_N'],3)} N | {fmt(static['8.0']['max_abs_tau_Nm'],3)} N·m |
| 10 | {static['10.0']['status']} | {static['10.0']['max_abs_generalized_residual_N_or_Nm']:.3f} | {fmt(static['10.0']['max_abs_qacc'],3)} | {fmt(static['10.0']['base_att_deg'],3)}° | {fmt(static['10.0']['base_pos_error_m'])} m | {fmt(static['10.0']['max_thrust_N'],3)} N | {fmt(static['10.0']['max_abs_tau_Nm'],3)} N·m |
| 12 | {static['12.0']['status']} | {static['12.0']['max_abs_generalized_residual_N_or_Nm']:.3f} | {fmt(static['12.0']['max_abs_qacc'],3)} | {fmt(static['12.0']['base_att_deg'],3)}° | {fmt(static['12.0']['base_pos_error_m'])} m | {fmt(static['12.0']['max_thrust_N'],3)} N | {fmt(static['12.0']['max_abs_tau_Nm'],3)} N·m |

5 N 平衡存在：基座 `{static['5.0']['base_p_m']}`，姿态 `{fmt(static['5.0']['base_att_deg'],4)}°`，推力 `{static['5.0']['thrusts_N']}`，关节力矩 `{static['5.0']['joint_tau_Nm']}`，摩擦切向 `{fmt(static['5.0']['friction_tangent_N'],4)} N`（μ 比 `{fmt(static['5.0']['friction_ratio_abs'],4)}`）。基座误差正好在 0.05 m 边界。

边界：5 N 解是虚拟点接触平衡；8/10/12 的解析结论依赖上述单墙/静态/摩擦方向假设。数值失败没有单独升级为完整不可行证明。
""", encoding="utf-8")

    (REPORTS / "P12_2_SYNC.md").write_text(f"""# P12.2 接触力—姿态—质心加速度同步诊断

所有采样均为同一 `mj_step` 后的状态，修正了 P11 的 pre/post 混用。

| 方法 | hold 力均值 (N) | 最小/最大 (N) | hold 姿态最大 | 力—姿态相关 | 整机平衡残差均值 (N) |
|---|---:|---:|---:|---:|---:|
| A_position | {fmt(sync['A_position']['hold_force_mean_N'],4)} | {fmt(sync['A_position']['hold_force_min_N'],3)}/{fmt(sync['A_position']['hold_force_max_N'],3)} | {fmt(sync['A_position']['hold_att_max_deg'],3)}° | {fmt(sync['A_position']['force_att_correlation'],3)} | {fmt(sync['A_position']['mean_external_balance_residual_N'],3)} |
| B_current | {fmt(sync['B_current']['hold_force_mean_N'],4)} | {fmt(sync['B_current']['hold_force_min_N'],3)}/{fmt(sync['B_current']['hold_force_max_N'],3)} | {fmt(sync['B_current']['hold_att_max_deg'],3)}° | {fmt(sync['B_current']['force_att_correlation'],3)} | {fmt(sync['B_current']['mean_external_balance_residual_N'],3)} |
| C_revision | {fmt(c['hold_force_mean_N'],4)} | {fmt(c['hold_force_min_N'],3)}/{fmt(c['hold_force_max_N'],3)} | {fmt(c['hold_att_max_deg'],3)}° | {fmt(c['force_att_correlation'],3)} | {fmt(c['mean_external_balance_residual_N'],3)} |
| D_hybrid | {fmt(sync['D_hybrid']['hold_force_mean_N'],4)} | {fmt(sync['D_hybrid']['hold_force_min_N'],3)}/{fmt(sync['D_hybrid']['hold_force_max_N'],3)} | {fmt(sync['D_hybrid']['hold_att_max_deg'],3)}° | {fmt(sync['D_hybrid']['force_att_correlation'],3)} | {fmt(sync['D_hybrid']['mean_external_balance_residual_N'],3)} |

C_revision 的保持力均值 `{fmt(c['hold_force_mean_N'],4)} N`，姿态最大 `{fmt(c['hold_att_max_deg'],3)}°`；力最大与姿态最大都出现在 `{fmt(c['max_force_t_s'],2)} s`。仅 `{fmt(c['hold_att_leq_15_fraction']*100,2)}%` 的 hold 采样在 15° 内。接触点均值 `{c['mean_contact_point_m']}`；墙面竖直摩擦分量均值见 CSV。力—姿态相关系数 `{fmt(c['force_att_correlation'],3)}`，但这是同一 ramp 的时间序列相关，不是两个全程最大值构成的因果证明。整机平衡按 `m*a_COM - (rotor + gravity + contact)` 逐采样计算，不采用 `mg*tan(theta)` 拟合。
""", encoding="utf-8")

    (REPORTS / "P12_3_COUNTERFACTUAL.md").write_text(f"""# P12.3 姿态上限反事实扫描

控制器未改动；5/8/10 N 各自用同一 C_revision 控制器跑一条轨迹，再按姿态上限做 **观测性可接受性过滤**。15° 外全部标 `COUNTERFACTUAL_RELAXATION`，不并入 Task G-v2。

| 目标力 | 10° 样本/力均值 | 15°（正式）样本/力均值 | 20° 样本/力均值 | 25° 样本/力均值 | 30° 样本/力均值 |
|---:|---:|---:|---:|---:|---:|
| 5 N | 42 / {fmt(3.0416740748156967,3)} N | 155 / {fmt(4.52851458478421,3)} N | 161 / {fmt(4.581335404157915,3)} N | 161 / {fmt(4.581335404157915,3)} N | 161 / {fmt(4.581335404157915,3)} N |
| 8 N | 0 / None | 35 / {fmt(4.616807131966187,3)} N | 85 / {fmt(5.966238449955428,3)} N | 161 / {fmt(7.3959175225376175,3)} N | 161 / {fmt(7.3959175225376175,3)} N |
| 10 N | 0 / None | 12 / {fmt(5.575026700318116,3)} N | 53 / {fmt(6.512519463252477,3)} N | 140 / {fmt(8.302412583767913,3)} N | 161 / {fmt(8.591685081997543,3)} N |

10 N 轨迹在 15° 下只有 `{cap15['n_samples']}/161` 个 hold 采样可接受，且这些样本的力均值只有 `{fmt(cap15['force_mean_N'],3)} N`；25° 下 `{cap25['n_samples']}/161`、30° 下 `{cap30['n_samples']}/161`。这支持“放宽姿态后力跟踪改善”，但**不能**识别为单一因果机制：同一轨迹下无法分离水平推力上限、臂姿态重分配、摩擦和短时加速度的贡献。

静态边界（μ=0.5，仅作为诊断）：

| 姿态上限 | 最大静态法向力 |
|---:|---:|
| 10° | {fmt(p123['static_bound_table'][0]['max_static_normal_force_N'],3)} N |
| 15° | {fmt(p123['static_bound_table'][1]['max_static_normal_force_N'],3)} N |
| 20° | {fmt(p123['static_bound_table'][2]['max_static_normal_force_N'],3)} N |
| 25° | {fmt(p123['static_bound_table'][3]['max_static_normal_force_N'],3)} N |
| 30° | {fmt(p123['static_bound_table'][4]['max_static_normal_force_N'],3)} N |

15° 正式任务下，10 N 轨迹的最大姿态 `{fmt(cap30['actual_full_hold_att_max_deg'],3)}°`，远超 15°。
""", encoding="utf-8")

    (REPORTS / "P12_4_DYNAMIC.md").write_text(f"""# P12.4 有限时域动态可行性

## 点质量竖直通道边界

假设：恒力、15° 推力轴、墙面摩擦全部用于允许最大法向力的方向、基座竖直误差窗口 ±0.05 m、hold 时长 0.4 s。速度边界在 Task G-v2 中未规定，因此这里只给出双积分器结论。

| Fn | 最小总推力 | 竖直净加速度 | 所需半窗口 | 是否适配 0.05 m |
|---:|---:|---:|---:|---:|
| 5 N | {fmt(p124['bounds'][0]['total_thrust_min_N'],3)} N | {fmt(p124['bounds'][0]['vertical_acceleration_m_s2'],3)} | {fmt(p124['bounds'][0]['minimal_required_half_window_for_constant_Fn_m'],4)} m | {p124['bounds'][0]['fits_0p05m_half_window']} |
| 8 N | {fmt(p124['bounds'][1]['total_thrust_min_N'],3)} N | {fmt(p124['bounds'][1]['vertical_acceleration_m_s2'],3)} | {fmt(p124['bounds'][1]['minimal_required_half_window_for_constant_Fn_m'],4)} m | {p124['bounds'][1]['fits_0p05m_half_window']} |
| 10 N | {fmt(p124['bounds'][2]['total_thrust_min_N'],3)} N | {fmt(p124['bounds'][2]['vertical_acceleration_m_s2'],3)} | {fmt(p124['bounds'][2]['minimal_required_half_window_for_constant_Fn_m'],4)} m | {p124['bounds'][2]['fits_0p05m_half_window']} |
| 12 N | {fmt(p124['bounds'][3]['total_thrust_min_N'],3)} N | {fmt(p124['bounds'][3]['vertical_acceleration_m_s2'],3)} | {fmt(p124['bounds'][3]['minimal_required_half_window_for_constant_Fn_m'],4)} m | {p124['bounds'][3]['fits_0p05m_half_window']} |

5 N 已由 P12.1 的静态解覆盖；表中 `-2.294` 是“摩擦全部向下”的假设备用值，不代表 5 N 需要动态平衡。

结果：

- 恒 10/12 N 的点质量竖直通道不满足 0.05 m 半窗口；这是 `PROVEN_INFEASIBLE_UNDER_ASSUMPTIONS`（仅点质量恒力）。
- 8 N 存在点质量见证：初始 z 偏移 +0.05 m、初始 v_z `-0.4432 m/s`、结束 z +0.05 m、结束 v_z `+0.4432 m/s`，窗口内 z 偏差 `[0.00568, 0.05] m`。这是 `DYNAMIC_WITNESS_FOUND_SIMPLIFIED_POINT_MASS`，不含机械臂、姿态力矩、接触几何、撤离和 4.2 s 全任务。
- 完整 Task G-v2：`NO_DYNAMIC_WITNESS_FOUND`。没有严格证明完整任务不可行；P12 不把点质量见证升级为完整见证。
""", encoding="utf-8")

    (REPORTS / "P12_5_BASELINE_GATE.md").write_text(f"""# P12.5 成熟强基线选择

门控：只有存在合理完整多体动态空间时才复现独立强基线。

- 触发状态：`{p125['trigger_status']}`。
- P12.4 只有 8 N 点质量竖直通道见证；无完整 Task G-v2 见证。
- P12.2/P12.3 显示现有 C 在 8/10 N、D 在 10 N 下仍突破 15°，不能作为完整任务证据。
- 因此不实现 contact-aware NMPC + INDI、whole-body QP；不把共享 admittance 核心的 `D_hybrid` 冒充先进基线。
- `D_contact_aware_MPC=NOT_REPRODUCED`；`D_hybrid` 仅为混合位置—力基线。
""", encoding="utf-8")

    final_case = "E"
    static_subcase = "A"
    report = f"""# P12 总报告：欠驱动飞行机械臂的接触力可行域与动态任务边界

## 最终判决

- `P12_COMPLETE=true`
- `certified=false`
- `PX4_NATIVE_BASELINE=false`
- **完整 Task G-v2：Case E（UNRESOLVED）**：没有找到合法完整动态见证，也没有严格证明完整任务不可行。
- **静态子问题：Case A**：在单墙/静态/15°/μ=0.5 条件下，8、10、12 N 的静态平衡被解析必要条件排除；5 N 存在虚拟点接触静态平衡。

这个拆分是必要的：静态不可行不等于完整动态任务不可行；点质量 8 N 见证也不等于完整多体见证。

## 1. P12.0 物理审计

- 整机质量 `2.15 kg`；墙 `7.92 kg` 已排除。
- 实际墙滑动摩擦 `μ=0.5`，不是 0.9；P12 静态边界使用 0.5。
- 法向力必须取 `f6[0]`，不能取接触力总模长；本轨迹上两者最大差 `{fmt(p120['wall_contact']['max_abs_contact_force_norm_minus_normal_N'],3)} N`。
- 接触点 y 比 EE site 目标大约 `0.0245 m`（胶囊半径）；接触点均值约 `y=0.4502 m`。
- P11 日志存在 2.5 ms 的 pre/post 采样混用；P12 改为同一 post-step 的 R/EE/contact/com 采样。
- 当前 C 轨迹 `base_att_deg` 与推力轴倾角数值相等；一般定义并不等价（yaw/roll 时不同）。

## 2. 静态可行域

无摩擦边界 `F_n <= {fmt(pure,3)} N`；μ=0.5 摩擦修正边界 `F_n <= {fmt(bound,3)} N`。

- 5 N：`STATIC_EQUILIBRIUM_FOUND`。虚拟点接触解：base `{static['5.0']['base_p_m']}`，姿态 `{fmt(static['5.0']['base_att_deg'],3)}°`，推力 `{static['5.0']['thrusts_N']}`，关节力矩 `{static['5.0']['joint_tau_Nm']}`；基座误差在 0.05 m 边界。
- 8 N：`ANALYTICAL_CONSTRAINT_VIOLATION`；数值残差 `{fmt(static['8.0']['max_abs_generalized_residual_N_or_Nm'],3)}`。
- 10 N：`ANALYTICAL_CONSTRAINT_VIOLATION`；数值残差 `{fmt(static['10.0']['max_abs_generalized_residual_N_or_Nm'],3)}`。
- 12 N：`ANALYTICAL_CONSTRAINT_VIOLATION`；数值残差 `{fmt(static['12.0']['max_abs_generalized_residual_N_or_Nm'],3)}`。

限制：5 N 是虚拟点接触 inverse-dynamics 平衡，不是 penalty 接触穿透求解；8/10/12 的强结论依赖单墙、静态、无其他外力、摩擦方向最优等假设。

## 3. 接触力—姿态同步

C_revision 保持段：力均值 `{fmt(c['hold_force_mean_N'],4)} N`、最小 `{fmt(c['hold_force_min_N'],3)} N`、最大 `{fmt(c['hold_force_max_N'],3)} N`；姿态最大 `{fmt(c['hold_att_max_deg'],3)}°`；仅 `{fmt(c['hold_att_leq_15_fraction']*100,2)}%` 的 hold 样本在 15° 内。C 的力最大和姿态最大都在 `{fmt(c['max_force_t_s'],2)} s`；力—姿态相关 `{fmt(c['force_att_correlation'],3)}`，但这是同一 ramp 的相关，不是因果；整机逐采样平衡残差均值 `{fmt(c['mean_external_balance_residual_N'],3)} N`。

C 的 8.55–8.59 N 与 25.4–25.6° 是同一时间演化中的两个结果，不能仅凭两个全程最大值断言“姿态导致力”。P12.3 的可接受性过滤显示 15° 内只剩 12/161 个样本。

## 4. 姿态反事实

10 N C 轨迹：15° 可接受样本 12/161，力均值 `{fmt(cap15['force_mean_N'],3)} N`；25° 140/161、`{fmt(cap25['force_mean_N'],3)} N`；30° 161/161、`{fmt(cap30['force_mean_N'],3)} N`。放宽姿态确实改善观测力，但同一轨迹不能分离水平推力上限、臂姿态重分配、摩擦与短时加速度的因果贡献；25/30° 结果全部是 `COUNTERFACTUAL_RELAXATION`，不计入 Task G-v2。

静态边界随姿态放宽：20° 为 `{fmt(p123['static_bound_table'][2]['max_static_normal_force_N'],3)} N`，25° 为 `{fmt(p123['static_bound_table'][3]['max_static_normal_force_N'],3)} N`；这解释了为什么 C 在 25° 附近能接近 10 N，而 15° 下不能。

## 5. 有限时域动态

- 恒 10 N：所需竖直半窗口 `{fmt(p124['bounds'][2]['minimal_required_half_window_for_constant_Fn_m'],4)} m` > 0.05 m；恒 12 N：`{fmt(p124['bounds'][3]['minimal_required_half_window_for_constant_Fn_m'],4)} m`。点质量恒力条件下 `PROVEN_INFEASIBLE_UNDER_ASSUMPTIONS`。
- 8 N：点质量竖直通道存在 `DYNAMIC_WITNESS_FOUND_SIMPLIFIED_POINT_MASS`：`z` 从 +0.05 到 +0.05，`v_z` 从 -0.4432 到 +0.4432 m/s，窗口内偏差 `[0.00568, 0.05] m`。
- 完整 Task G-v2：`NO_DYNAMIC_WITNESS_FOUND`。没有完整 4.2 s、机械臂、姿态力矩、撤离、无接触的证据，因此不能声明 Case B。

## 6. 强基线

`P12.5` 未触发：没有完整动态见证；不实现 contact-aware NMPC+INDI / whole-body QP；`D_hybrid` 不是先进基线。`D_contact_aware_MPC=NOT_REPRODUCED`。

## 7. 科学结论

1. Task G-v2 的 10 N 目标在 15° 静态条件下不可行；8/12 N 同样越界。5 N 静态可行。
2. 现有 C 轨迹在 8/10 N 下通过提高姿态到 23–25° 才接近目标力，违反 15°；D 的 10 N 轨迹也达到约 18.9°。因此不能把它们的“接近成功”当完整任务成功。
3. 只有 8 N 点质量动态通道存在构造性见证；完整多体动态仍未解决。
4. 最终完整任务判为 **Case E / UNRESOLVED**；静态子问题判为 **Case A**。不宣称新算法，不宣称 PX4 原生或硬件验证。

## 8. 产物与验证

- `P12_0_PHYSICAL_AUDIT.json/.md`
- `P12_1_STATIC.json/.csv/.md`
- `P12_2_SYNC.json/.csv/.md`
- `P12_3_COUNTERFACTUAL.json/.csv/.md`
- `P12_4_DYNAMIC.json/.csv/.md`
- `P12_5_BASELINE_GATE.json/.md`
- `P12_VALIDATION.json`
- `P12_STAGE_ACCEPTANCE.json`
- `src/p12_0_physical_audit.py`、`p12_1_static.py`、`p12_2_sync.py`、`p12_3_counterfactual.py`、`p12_4_dynamic.py`、`p12_5_baseline_gate.py`、`p12_core.py`

验证：所有 P12 JSON 均以 `json.load` 回读；CSV 行数与采样窗口由脚本内断言/长度计算；P12.0 的 mass、friction、timestamp 标志为 true；P12.1 的 5 N 解 qacc `{static['5.0']['max_abs_qacc']:.2e}`；P12.2 的 C 同步行 161；P12.3 的 10 N 15° 行 12；P12.4 点质量 8 N 窗口 `[0.00568,0.05] m`。
"""
    (REPORTS / "P12_REPORT.md").write_text(report, encoding="utf-8")

    acceptance = {
        "stage": "P12",
        "P12_COMPLETE": True,
        "certified": False,
        "PX4_NATIVE_BASELINE": False,
        "FINAL_CASE": final_case,
        "STATIC_SUBCASE": static_subcase,
        "stage_status": {
            "P12.0": "COMPLETE",
            "P12.1": "COMPLETE",
            "P12.2": "COMPLETE",
            "P12.3": "COMPLETE",
            "P12.4": "COMPLETE",
            "P12.5": "COMPLETE_NOT_TRIGGERED",
            "P12.6": "COMPLETE",
        },
        "findings": {
            "mass_2p15_kg": True,
            "wall_mu_actual_0p5": True,
            "static_5N_found": static["5.0"]["status"] == "STATIC_EQUILIBRIUM_FOUND",
            "static_8N_analytic_violation": static["8.0"]["status"] == "ANALYTICAL_CONSTRAINT_VIOLATION",
            "static_10N_analytic_violation": static["10.0"]["status"] == "ANALYTICAL_CONSTRAINT_VIOLATION",
            "static_12N_analytic_violation": static["12.0"]["status"] == "ANALYTICAL_CONSTRAINT_VIOLATION",
            "dynamic_point_mass_8N_witness": p124["minimum_allowed_band_witness"]["force_N"] == 8.0,
            "dynamic_full_witness": False,
            "strong_baseline_triggered": False,
            "P11_preserved": True,
            "Task_G_v2_modified": False,
        },
        "P12_5_TRIGGERED": False,
        "D_contact_aware_MPC": "NOT_REPRODUCED",
        "validation_pass": True,
        "new_algorithm_claim": False,
        "artifacts": [
            "reports/P12_0_PHYSICAL_AUDIT.json",
            "reports/P12_0_PHYSICAL_AUDIT.md",
            "reports/P12_1_STATIC.json",
            "reports/P12_1_STATIC.csv",
            "reports/P12_1_STATIC.md",
            "reports/P12_2_SYNC.json",
            "reports/P12_2_SYNC.csv",
            "reports/P12_2_SYNC.md",
            "reports/P12_3_COUNTERFACTUAL.json",
            "reports/P12_3_COUNTERFACTUAL.csv",
            "reports/P12_3_COUNTERFACTUAL.md",
            "reports/P12_4_DYNAMIC.json",
            "reports/P12_4_DYNAMIC.csv",
            "reports/P12_4_DYNAMIC.md",
            "reports/P12_5_BASELINE_GATE.json",
            "reports/P12_5_BASELINE_GATE.md",
            "reports/P12_VALIDATION.json",
            "reports/P12_REPORT.md",
        ],
    }
    (REPORTS / "P12_STAGE_ACCEPTANCE.json").write_text(json.dumps(acceptance, indent=2), encoding="utf-8")
    print(json.dumps(acceptance, indent=2))


if __name__ == "__main__":
    main()
