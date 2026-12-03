# P13 欠驱动飞行机械臂方向性动量约束与完整任务动态可行性

## 最终结论

**`FINAL_VERDICT = UNRESOLVED`；`FULL_TASK_G_V2 = UNRESOLVED`。**

- `FULL_DYNAMIC_WITNESS_FOUND = false`：没有找到同时满足接触、力跟踪、15° 姿态、基座容差、撤离和 0.20 s 无接触的完整轨迹。
- `NECESSARY_CONDITION_VIOLATION = true`，但仅限点质量/恒力/有利摩擦假设下的必要条件；**不是全系统物理不可行证明**。
- `NO_WITNESS_FOUND = true`，仅覆盖 P13.4 的 14 个探索性候选，不是全局搜索，也不是正式门控搜索。
- `MODEL_OR_TASK_INCONSISTENCY = false`：P13 发现的是 P12.3/P12.4 的语义与假设问题，不是模型或冻结任务的定义冲突。
- `certified=false`，`PX4_NATIVE_BASELINE=false`，P12.5/P13.6 强基线门控均未触发。
- **P13.4 门控未严格满足**：P13.3 未构造严格的完整系统外近似，因此 P13.4 只能作为诊断性候选回放，不能当作“通过必要条件初筛后的正式见证搜索”。

## P13.0 冻结与语义修订

- P12 静态结论：`ANALYTICAL_CONSTRAINT_VIOLATION`，只覆盖 P12 声明的静态假设与 8/10/12 N 目标；5 N 静态平衡仍只是虚拟点接触反动力学平衡。
- P12.3 改称 `POST_HOC_ADMISSIBILITY_FILTER_ON_THE_SAME_TRAJECTORY`：姿态阈值是对同一轨迹的事后筛选，不是重跑控制器的因果反事实。
- P12.4 的 8 N 结果改称 `RELAXED_POINT_MASS_CANDIDATE`：有利摩擦假设、无机械臂/接触几何/力矩/撤离，不是完整多体 `DYNAMIC_WITNESS_FOUND`。
- 模型 SHA 与 Task G-v2 记录一致：`True`；P11 与 Task G-v2 未被编辑。

## P13.1 方向性动量必要条件

条件（逐样本）：

\[
a_z - \cot(15^\circ)\,a_n \ge \frac{F_n(\cot 15^\circ-\mu)-mg}{m}
\]

其中 `a_n=a_com_y`（向墙内为正）、`a_z=a_com_z`，不是机身原点加速度。15° 下 `cot=3.7320508`，μ=0.5，m=2.15 kg。

| 轨迹 | 15°内样本 | gap 均值 | gap 最小 | gap p95 | 窗口积分 | 结论 |
|---|---:|---:|---:|---:|---:|---|
| A_position | 161/161 | 9.2391 | 4.9955 | 9.6148 | 3.6954 | NECESSARY_CONDITION_HOLDS_ON_THIS_TRAJECTORY |
| B_current | 161/161 | 2.8049 | 2.0457 | 5.0747 | 1.1239 | NECESSARY_CONDITION_HOLDS_ON_THIS_TRAJECTORY |
| C_revision | 12/161 | 1.2672 | -0.3879 | 1.9829 | -1.2871 | NECESSARY_CONDITION_VIOLATED_ON_THIS_TRAJECTORY |
| D_hybrid | 92/161 | 3.5840 | 0.8493 | 6.1292 | 0.7809 | NECESSARY_CONDITION_HOLDS_ON_THIS_TRAJECTORY |

关键限制：
- C_revision 只有 12/161 个样本同时满足姿态与推力轴 ≤15°，整条 C 轨迹不能当作 15° 轨迹；其窗口积分 `-1.2871` 为负。
- A_position 的接触力极弱（hold 均值约 0.378 N），条件不是空，但不能用于 8–12 N。
- B_current 的有效样本满足必要条件，但 hold 力均值只有 4.63 N，达不到 8–12 N。
- 该条件只是整机牛顿—欧拉方程在特定方向上的必要投影；未包含机械臂行程、接触点、力矩和撤离。

## P13.2 8 N 简化轨迹的接触一致性

**`status = RELAXED_POINT_MASS_TRAJECTORY`。**

- 法向力 8 N 被假设为常数，摩擦 4 N 恰在 `μF_n=4 N` 锥边界；没有余量。
- 候选把竖直摩擦固定为向下，但初始 `v_z=-0.4432 m/s` 向下；真实滑动摩擦应向上，第一帧方向就相反。
- `v_z` 在窗口内由负变正；真实摩擦必须反向，候选没有模式切换。
- 同初态按真实摩擦方向重放：`e_cross=0.0335 m`、`e_end=0.1507 m`，不在 ±0.05 m 内。
- 没有接触点是否在墙面、机械臂行程/速度/力矩、撤离和 0.20 s 无接触检查。

因此 P12.4 的 8 N 结果不能升级为完整见证；它只是有利摩擦假设下的净力外层候选。

## P13.3 有限时域必要条件与任务边界

冻结 Task G-v2：目标 10 ± 2 N（**不是恒 10 N**），hold 3.20–3.60 s，姿态 ≤15°，基座 ±0.05 m，电机 0–20 N，关节 ±5 N·m / ≤8 rad/s，截止 4.2 s，撤离后 ≥0.20 s 无接触。

- 恒 10 N 点质量：所需半窗口 `0.05223 m` > `0.05 m`，`NECESSARY_CONDITION_VIOLATION_POINT_MASS`。
- 8–12 N 带、摩擦反抗下滑：最小向上加速度 `5.9372 m/s²`，最小半偏移 `0.0594 m` > `0.05 m`，点质量层面违反。
- 8 N 有利摩擦候选半窗口 `0.02216 m`，形式上可放进 0.05 m，但 P13.2 已判定摩擦方向不成立，只能是 `RELAXED_CANDIDATE_ONLY`。
- 完整系统外近似：`NOT_RIGOROUSLY_CONSTRUCTED`。基座位移容差不是整机质心位移容差，任务也没有基座速度上限；因此没有严格全系统不可行证明。

## P13.4 完整多体动态见证搜索（探索性）

**门控状态：`EXPLORATORY_CANDIDATE_REPLAY_ONLY`。这不是通过 P13.3 必要条件初筛后的正式搜索。**
原因：P13.3 没有严格的完整系统外近似；点质量 8–12 N 界不是完整系统的必要条件，因为机械臂可相对基座运动。以下只是诊断性回放。

共 14 个候选，全部 4.2 s 原始动力学前向回放；参数扫描，不是全局优化，也不发布成功率表。

| 候选 | hold 均值 N | hold min/max N | 姿态 max° | 力跟踪 | 安全 | 结论 |
|---|---:|---:|---:|---|---|---|
| C8_pen0.10 | 4.72796502157827 | 2.651445890500545/5.584243030562442 | 14.205 | False | True | HOLD_FORCE_PASS,FORCE_TRACKING_PASS,COULOMB_CONE |
| C8_pen0.20 | 7.3959175225376175 | 3.9943206283735226/9.70715401077316 | 23.731 | False | False | HOLD_FORCE_PASS,FORCE_TRACKING_PASS,BASE_TARGET_PASS |
| C8_pen0.30 | 7.3959175225376175 | 3.9943206283735226/9.70715401077316 | 23.731 | False | False | HOLD_FORCE_PASS,FORCE_TRACKING_PASS,BASE_TARGET_PASS |
| C8_gain0.3 | 2.4977416942454274 | 1.2410320748118222/3.163283454698194 | 8.462 | False | True | HOLD_FORCE_PASS,FORCE_TRACKING_PASS,COULOMB_CONE |
| C8_gain0.5 | 3.930883681236511 | 1.9447617701949957/5.082177338584594 | 13.370 | False | True | HOLD_FORCE_PASS,FORCE_TRACKING_PASS,COULOMB_CONE |
| C8_gain0.8 | 6.087524355247301 | 3.134496776361409/8.037071830307417 | 20.490 | False | False | HOLD_FORCE_PASS,FORCE_TRACKING_PASS,BASE_TARGET_PASS |
| B8_current | 4.3788677390462585 | 1.8616088929565786/5.103772405316658 | 13.669 | False | True | HOLD_FORCE_PASS,FORCE_TRACKING_PASS,CONTACT_RELEASE_PASS |
| A8_position | 0.3776348594988973 | 0.0/3.161575624279512 | 3.938 | False | True | HOLD_FORCE_PASS,FORCE_TRACKING_PASS,COULOMB_CONE |
| C9_default | 8.15954805324405 | 4.553555471886142/10.390501629248847 | 25.051 | False | False | HOLD_FORCE_PASS,FORCE_TRACKING_PASS,BASE_TARGET_PASS |
| C10_default | 8.591685081997543 | 5.096549441757137/10.641855677405626 | 25.556 | False | False | FORCE_TRACKING_PASS,BASE_TARGET_PASS,SAFETY_PASS |
| C11_default | 8.831030477797977 | 5.400215691714163/10.757829832720201 | 25.738 | False | False | CONTACT_TARGET_PASS,FORCE_TRACKING_PASS,BASE_TARGET_PASS |
| C12_default | 8.971842159193214 | 5.390925368889795/10.851365878361628 | 25.813 | False | False | CONTACT_TARGET_PASS,FORCE_TRACKING_PASS,BASE_TARGET_PASS |
| C8_qoff_+0.01 | 7.420070925471706 | 3.94829615109666/9.720444344646804 | 23.739 | False | False | HOLD_FORCE_PASS,FORCE_TRACKING_PASS,BASE_TARGET_PASS |
| C8_qoff_-0.01 | 7.392131950968986 | 3.9656040528495495/9.708073386158071 | 23.733 | False | False | HOLD_FORCE_PASS,FORCE_TRACKING_PASS,BASE_TARGET_PASS |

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
- 探索性有限搜索无见证：`NO_WITNESS_FOUND`；只在 14 个候选范围内成立，不是正式门控搜索。
- 点质量/恒力/有利摩擦假设下存在必要条件的数值冲突：`NECESSARY_CONDITION_VIOLATION`，不能写成物理不可行证明。
- `certified=false`，`PX4_NATIVE_BASELINE=false`；P12.3/P12.4 的旧语义已在 P13.0 修正。
