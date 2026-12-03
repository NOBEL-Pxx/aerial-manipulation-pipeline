# P11.3 Task G 退出失败归因与基线修复

**结论：原 Task G 的失败不是单一“增益不对”，而是接触力积分饱和、退出时冻结内部偏移、以及臂 IK 使用指令 base 而非实测 base 三者叠加；修复后能释放接触，但同一末端点无法同时满足 0.02 m 接触目标误差与持续无接触撤离。**

## 1. 原 Task G 保持段

B_current（P9.5/P10.4 旧 admittance）：

- 10 N 设定值在保持段持续有效，但实际接触力长期约 5.1 N；
- 力积分把内部 `force_penetration` 推到 0.10 m 上限；
- 3.75 s 时 `target_y=0.5255 m`（接触目标 0.4255 m + 0.10 m 偏移），`base_target_y=0.1055 m`；
- 实际末端 y 约 0.4254 m，实际 base y 约 0.0243 m，接触力约 5.2 N；
- 保持窗口 3.48–3.7975 s，共 128 采样，0.32 s，力范围 5.001710756675019–5.1998485899907685 N。

这说明“期望分配残差”不是实际推力超限；实际问题是力环积分在持续误差下饱和。

## 2. 退出段

3.80 s 进入 retreat 时，旧逻辑只是冻结 `force_penetration` 并减去 `retreat`：

- 3.80 s 的 `target_y` 仍为 0.5255 m，`base_target_y` 仍为 0.1055 m；
- 4.20 s 的 `target_y` 约 0.5055 m，`base_target_y` 约 0.0855 m；
- 实际 base y 约 0.022578829171666814 m；
- 末端仍接触 l2，最终力 4.687571935896637 N；
- 最终 EE 对接触目标误差 0.007021602155684346 m；
- `FULL_TASK_G_PASS=false`。

退出窗口的逐控制步 trace（0.0025 s，`P11_3_EXIT_TRACE.csv`，400 行/两方法）包含：

- 实际末端 `ee_y_m`、`ee_vy_m_s`；
- 接触法向力 `sum_normal_force_N`、最大穿透 `max_penetration_m`；
- `base_y_m`、`base_vy_m_s`、姿态和基座误差；
- 关节 `qd` 最大值、`tau_cmd_max_Nm`、`tau_applied_max_Nm`、`thrust_sum_N`；
- 最后有效控制步 4.1975 s；最后保持段有效力控制步 3.7975 s。

因此退出失败可逐项追溯到实际法向位置/速度、接触力、关节速度和力矩，而不是只看分配残差。

另一个实现问题：旧 `p7_core` 用**指令 base target**做臂 IK（`p_nom`），不是实测 base pose。base 跟踪滞后会直接变成末端误差，retreat 时更明显。

## 3. 基线修复（BASELINE_REVISION）

`src/p11_core.py` 从 `p7_core.py` 复制并版本化，默认保持旧行为；新增：

- `retreat_mode="legacy"`：保持 P7/P9/P10 原行为；
- `retreat_mode="force_exit"`：retreat 开始时关闭力通道，把 `force_penetration` 在 `force_exit_ramp_s` 内平滑降到 0；
- `arm_base_mode="actual"`：臂 IK 使用实测 base pose；
- `force_anti_windup=True`：在 penetration 上/下界处做条件积分，避免向已饱和方向继续积分；
- 日志字段 `phase`、`force_control_active`、`force_penetration_m`、`force_effective_m`、`retreat_m`、`target_y_m`、`base_target_y_m`、`force_meas_prev_N`、`force_des_N`。

legacy parity 与 `p7_core` 的 Task G 主正例逐项一致：

- `final_pos_abs=6.670011765130823e-16 m`（浮点噪声级）
- final force 4.687571935896637 N
- last contact 4.1975 s
- `task_success=true`（但原 Task G 的未定义项仍未定义）

C_revision（`force_exit` + `actual` + 条件积分抗饱和 + 较低力环增益）：

- 首次接触 2.905 s；
- 保持 0.4075 s，力 5.001207743885405–5.740041069804401 N；
- 最后接触 3.99 s，无接触 0.21 s；
- 最终 EE 对接触目标误差 0.027503835953761373 m；
- 最大力 20.89549911905258 N；
- 最大姿态 14.456739913965947°；
- 最终 base y 0.03888690737202128 m，base 误差 0.03643234545756703 m。

抗饱和已启用，但 0.10 m 上界仍被到达；它只能阻止继续向饱和方向积分，不能把实际 5 N 变成 10 N。C 释放了接触，但最终末端位置超过原 Task G 的 0.02 m 限；如果缩小 retreat 让末端回到 0.02 m，则无接触保持时间不足 0.20 s。因此原 Task G 的“接触目标”和“撤离目标”互相牵制，原任务定义不足。

## 4. 判定

- `B_current FULL_TASK_G=false`
- `C_revision FULL_TASK_G=false`
- `C_revision releases contact=true`
- 原 Task G 未定义：retreat 目标、无接触保持时长、base 位置容差、10 N 设定值容差。
- 所有修复标注 `BASELINE_REVISION`，不称为原创控制算法。

**产物：** `reports/P11_3_TASK_G_AUDIT.json`、`reports/P11_3_TASK_G_AUDIT.md`、`reports/P11_3_EXIT_TRACE.csv`、`src/p11_core.py`、`src/p11_3_task_g_audit.py`。
