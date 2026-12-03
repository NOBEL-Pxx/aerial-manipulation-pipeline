# P10.3｜12 秒慢速轨迹重新验收

**状态：** 机器复验完成；不是原 Task R 的验收。`certified=false`。

## 1. 任务身份先锁定

- 原 Task R：C2、`0.55 kg`、`2.0 Hz`、**3.0 s 截止**、6 周期、`phase=4.19`、误差门（按实际代码为 RMS）≤0.12 rad、姿态 ≤15°。
- P9.3 的 `B_0.25×`：`0.5 Hz`、**12.0 s**、6 周期、同一路径与 phase。
- P10 将后者单独定义为 **`Task R-12`**：同路径、同 6 周期、同 phase，但截止时间为 12.0 s。

**原 Task R 未声明允许 12.0 s 截止**（`deadline_explicitly_allowed_by_original_Task_R=false`）。因此：

> `Task R-12` 的成功能否成立，与原 3.0 s Task R 无关；不得迁移成 Task R 成功。

## 2. 六周期与时域

| 项目 | 结果 |
|---|---|
| 声明周期 | 6.0 |
| 频率 | 0.5 Hz |
| 时长 | 12.0 s |
| 控制采样 | 4800 |
| 首采样 | 0.0 s |
| 末采样 | 11.9975 s |
| 物理仿真终点 | 12.0 s |
| 六周期完整 | `true`（12.0 × 0.5 = 6；末采样 + DT 覆盖 12.0 s） |

没有中途截断或只取前几周期；但“完整 6 周期”不等于“原 Task R 的 3 s 截止”。

## 3. 实际动态与安全约束

| 指标 | 最大值 | 限制 | 结果 |
|---|---:|---:|---|
| 实际单电机推力 | 10.1628 N | 0–20 N | 合法 |
| 命令单电机推力 | 11.6418 N | 0–20 N | 合法 |
| 关节力矩 | 5.0 N·m | ±5 N·m | 边界，0 次超限 |
| 关节速度 | 6.7373 rad/s | 8 rad/s | 合法，裕量 1.2627 |
| 基座姿态 | 12.7016° | 15° | 合法，裕量 2.2984° |
| 基座 `|y|` | 0.199427 m | ≤0.30 m | 合法，裕量 0.100573 m |
| 离墙净空 | 0.097895 m | ≥0.005 m | 合法，裕量 0.092895 m |
| 接触法向力 | 0 N | — | 全程无接触 |
| 额外 `xfrc` / `qfrc` | 0 / 0 | — | 无虚假机身力/关节力 |

`task_error=0.027407207879833726`，`task_success=true`（按实际代码的 RMS + 姿态口径）。

## 4. 控制分配与实际施力分离

| 指标 | 最大值/计数 | 解释 |
|---|---:|---|
| `r_cmd_opt` | 0.10660701043032057 | 启动段 11 个采样点期望不可完整分配 |
| `r_cmd_pinv` | 0.19735218989975062 | 控制器命令在同样 11 点偏离期望 |
| `r_actual_des` | 0.9818755309063698 | 4778 点实际推力与期望不同，主要是一阶电机滞后 |
| `r_track` | 0.98187553090637 | 命令到实际推力同样 4778 点有差异 |
| `r_inj_body` | 6.6404661512314e-15 | `A f_actual` 与 `xfrc` 机体系一致 |
| `r_inj_world` | 4.828592746002905e-16 | 世界系一致 |
| `motor_update_err` | 0.0 | 一阶响应/上下界一致 |
| `cmd_order_err` | 0.0 | trim 后 clip 顺序一致 |
| `tau_consistency_err` | 0.0 | 关节力矩注入一致 |
| `extra_xfrc/qfrc` | 0 / 0 | 无额外力 |

结论：

- 实际施力路径合法：没有绕过旋翼动力学、没有绕过电机上下界、没有额外机身力。
- 期望分配不完整：11 个启动采样点的 `r_cmd_opt > 1e-3`。
- 命令/电机滞后可见：4778 点 `r_actual_des > 1e-3`；这不是注入不一致。
- `r_cmd_pinv` 与 `r_cmd_opt` 同为 11 点，说明控制器命令也未能补足这 11 点的期望。
- 不能把 0.9819 的 actual-vs-desired 残差当作“物理约束违约”；它主要反映一阶电机响应与期望的差异。

## 5. 误差语义的关键分裂

| 口径 | 结果 | 说明 |
|---|---:|---|
| 实际代码 RMS | `0.027407` ≤0.12 | `task_success=true` |
| 严格全时域最大误差 | `0.436533` >0.12 | `strict_max_task_success=false` |
| 最大误差发生 | 启动瞬态（初始 `0.433315`） | 12 s 也没有消除初始误差 |

因此：

- 按实际 RMS 口径，`Task R-12` 达到任务层成功；
- 按 P9.1 文本可能被读成的“全时域最大 ≤0.12”口径，`Task R-12` 仍失败；
- 12 s 只把 RMS 拉低，没有把最大启动误差拉低到 0.12 以下；
- 这再次说明原任务文本必须明确 RMS vs max，否则“成功”不可比较。

## 6. 分类

P10 的分类必须基于实际施力审计，而不是只看 `r_cmd_opt`：

```text
classification_primary   = TIME_RELAXED_PHYSICAL_WITNESS
classification_secondary = COMMAND_ALLOCATION_SHORTFALL
strict_witness_including_desired_wrench = false
actual_physical_execution_valid = true
desired_allocation_shortfall = true
```

解释：

- **实际物理层：** 实际推力合法、注入一致、无额外力、无接触；`TIME_RELAXED_PHYSICAL_WITNESS` 成立（但只在 RMS 任务口径下）。
- **严格见证层：** 期望 wrench 未完整实现；`COMMAND_ALLOCATION_SHORTFALL` 成立；严格 desired-wrench 见证为 `false`。
- **不是** `TIME_RELAXED_INVALID_APPLIED_WRENCH`：`r_inj` 为 1e-15 量级。
- **不是** `UNRESOLVED`：实际物理与任务 RMS 都有明确数值；但任务语义仍有 RMS/max 分裂，需在报告中保留。

## 7. 结论

12 s 轨迹的准确表述是：

> **物理执行合法、实际注入一致；但期望 wrench 在启动段不可完整分配，控制器命令与电机跟踪也存在 shortfall；按实际 RMS 口径达到 `Task R-12` 任务成功，按严格最大误差口径失败；它不是原 3 s Task R 的见证。**

不能用它证明“3 s Task R 成功”，也不能用 `r_cmd_opt=0` 之外的单一口径把它说成“完整物理见证”。

## 8. 证据文件

- `reports/P10_3_12S_REACCEPTANCE.json`
- `reports/P10_1_ALLOCATION_AUDIT.json`
- `reports/P10_1_12S_STEP_LOG.csv`
