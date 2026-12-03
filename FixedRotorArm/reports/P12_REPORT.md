# P12 总报告：欠驱动飞行机械臂的接触力可行域与动态任务边界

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
- 法向力必须取 `f6[0]`，不能取接触力总模长；本轨迹上两者最大差 `4.837 N`。
- 接触点 y 比 EE site 目标大约 `0.0245 m`（胶囊半径）；接触点均值约 `y=0.4502 m`。
- P11 日志存在 2.5 ms 的 pre/post 采样混用；P12 改为同一 post-step 的 R/EE/contact/com 采样。
- 当前 C 轨迹 `base_att_deg` 与推力轴倾角数值相等；一般定义并不等价（yaw/roll 时不同）。

## 2. 静态可行域

无摩擦边界 `F_n <= 5.651 N`；μ=0.5 摩擦修正边界 `F_n <= 6.526 N`。

- 5 N：`STATIC_EQUILIBRIUM_FOUND`。虚拟点接触解：base `[-4.1240419655730716e-05, 0.04945258566848157, 1.57616371347105]`，姿态 `13.788°`，推力 `[6.295151626239695, 6.305939595301115, 4.207708217311193, 4.186896739965556]`，关节力矩 `[0.00018041968144346112, 0.6264365619371992, -0.320564136965573]`；基座误差在 0.05 m 边界。
- 8 N：`ANALYTICAL_CONSTRAINT_VIOLATION`；数值残差 `1.191`。
- 10 N：`ANALYTICAL_CONSTRAINT_VIOLATION`；数值残差 `2.807`。
- 12 N：`ANALYTICAL_CONSTRAINT_VIOLATION`；数值残差 `4.423`。

限制：5 N 是虚拟点接触 inverse-dynamics 平衡，不是 penalty 接触穿透求解；8/10/12 的强结论依赖单墙、静态、无其他外力、摩擦方向最优等假设。

## 3. 接触力—姿态同步

C_revision 保持段：力均值 `8.5917 N`、最小 `5.097 N`、最大 `10.642 N`；姿态最大 `25.395°`；仅 `7.45%` 的 hold 样本在 15° 内。C 的力最大和姿态最大都在 `3.60 s`；力—姿态相关 `0.986`，但这是同一 ramp 的相关，不是因果；整机逐采样平衡残差均值 `0.526 N`。

C 的 8.55–8.59 N 与 25.4–25.6° 是同一时间演化中的两个结果，不能仅凭两个全程最大值断言“姿态导致力”。P12.3 的可接受性过滤显示 15° 内只剩 12/161 个样本。

## 4. 姿态反事实

10 N C 轨迹：15° 可接受样本 12/161，力均值 `5.575 N`；25° 140/161、`8.302 N`；30° 161/161、`8.592 N`。放宽姿态确实改善观测力，但同一轨迹不能分离水平推力上限、臂姿态重分配、摩擦与短时加速度的因果贡献；25/30° 结果全部是 `COUNTERFACTUAL_RELAXATION`，不计入 Task G-v2。

静态边界随姿态放宽：20° 为 `9.385 N`，25° 为 `12.825 N`；这解释了为什么 C 在 25° 附近能接近 10 N，而 15° 下不能。

## 5. 有限时域动态

- 恒 10 N：所需竖直半窗口 `0.0522 m` > 0.05 m；恒 12 N：`0.0823 m`。点质量恒力条件下 `PROVEN_INFEASIBLE_UNDER_ASSUMPTIONS`。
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

验证：所有 P12 JSON 均以 `json.load` 回读；CSV 行数与采样窗口由脚本内断言/长度计算；P12.0 的 mass、friction、timestamp 标志为 true；P12.1 的 5 N 解 qacc `1.65e-07`；P12.2 的 C 同步行 161；P12.3 的 10 N 15° 行 12；P12.4 点质量 8 N 窗口 `[0.00568,0.05] m`。
