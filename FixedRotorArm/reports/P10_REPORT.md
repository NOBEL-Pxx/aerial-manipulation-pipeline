# P10 总报告｜飞行机械臂物理见证重判与任务语义闭合

**阶段：** P10  
**状态：** 审计完成；`certified=false`  
**约束：** 未修改 P9 原始日志、控制器、仿真模型；未新增控制器；未重新大规模扫描；未声明算法创新。

## 1. 执行摘要

P10 把此前混在一起的“期望 wrench 分配失败”和“实际物理施力违约”拆开审计，得到以下结论：

1. **12 s 慢速轨迹不是物理约束违约。** 实际推力在 0–20 N；`xfrc_applied` 与实际旋翼 `A f_actual` 一致到 `6.6e-15`；`qfrc_applied` 一致；无额外机身力/关节力。失败/差异来自期望分配与一阶电机跟踪，不是 MuJoCo 注入了错误 wrench。
2. **12 s 仍有期望分配不足。** 启动段 11 个采样点 `r_cmd_opt > 1e-3`（最大 `0.106607`）；`r_cmd_pinv` 最大 `0.197352`；`r_actual_des` 在 4778 点超过 `1e-3`（最大 `0.981876`），主要来自电机滞后。因此它只能算 `TIME_RELAXED_PHYSICAL_WITNESS` + `COMMAND_ALLOCATION_SHORTFALL`，不是严格 desired-wrench 见证。
3. **12 s 不是原 Task R。** 原 Task R 截止 3.0 s；12 s 只作为单独 `Task R-12`。按实际代码 RMS，`task_error=0.027407` 成功；按严格全时域最大，`0.436533 > 0.12` 失败。不能迁移成 3 s Task R 成功。
4. **Task R 原任务仍无见证。** `task_error` 实际定义为“每步三关节最大绝对误差、全时域 RMS、含 `t=0`、不排除启动瞬态、覆盖 6 周期”。C2 初始误差 `0.4333148337422221`。若“≤0.12”指全时域最大，则原任务从 `t=0` 即冲突；若按实际 RMS，则不构成逻辑不可能，但 C2 仍失败。新建 `R-M-q` 只解决位置初态（RMS `0.069589`），但姿态 `31.1997°` 仍失败；`R-M-q+qd` 更差。
5. **Task G 未完成完整操作。** hold 内最长连续 5–30 N 窗口 `0.32 s`、力 `5.0017–5.1998 N`，`CONTACT_DWELL_PASS=true`；但 10 N 跟踪未实现（均值 `5.1297 N`），退出结束时 `4.1975 s` 仍有 l2 接触、力 `4.6876 N`，`RETREAT_PASS=false`，`FULL_TASK_G_PASS=FAIL`。9/9 重复的 hold 通过，9/9 完整 Task G 失败。P9.5 的 `6/9` 保留为旧 dwell/safety 口径，不是完整 Task G 正例。
6. **因此 P10 的科学结论是：** 现在缺的不是“再找一个新算法”，而是任务语义锁定、期望分配/电机动态跟踪闭合、接触退出闭合。P11 应先做成熟基线闭合，再决定是否值得新方法研究。

## 2. P10.1：控制分配与实际施力

### 2.1 信号来源

- `A_MIX` / `A_MIX_PINV`：`src/fra_lib.py:51-57`。
- 期望 `fz=||f_des_world||`、`mix_des=[fz,m_des_body]`：`src/fra_lib.py:391-397`。
- 命令 `cmd=A_MIX_PINV@mix_des`、trim、`clip(0,20)`：`src/fra_lib.py:393-396`。
- 电机一阶响应 `alpha=1-exp(-DT/0.035)`、再 `clip(0,20)`：`src/fra_lib.py:399-401`。
- 旋翼力/力矩 `f_world=R@f_body`、`m_world=R@m_body`：`src/fra_lib.py:403-412`。
- `xfrc_applied` 世界系注入：`src/fra_lib.py:413-416`；`qfrc_applied[6:9]=tau`：`src/fra_lib.py:417-418`。
- 分配残差定义 `min ||D^-1(A f-w_des)||`：`src/p9_check.py:30-35`。

### 2.2 12 s 关键数值

| 指标 | 数值 |
|---|---:|
| `r_cmd_opt` 最大 | `0.10660701043032057` |
| `r_cmd_pinv` 最大 | `0.19735218989975062` |
| `r_actual_des` 最大 | `0.9818755309063698` |
| `r_inj_body` 最大 | `6.6404661512314e-15` |
| `r_inj_world` 最大 | `4.828592746002905e-16` |
| 期望分配超阈点数 | 11 / 4800 |
| 命令 shortfall 点数 | 11 / 4800 |
| 实际 vs 期望超阈点数 | 4778 / 4800 |
| `cmd_order_err` / `motor_update_err` | 0 / 0 |
| `tau_consistency_err` | 0 |
| 额外 `xfrc` / `qfrc` | 0 / 0 |
| 实际/命令推力 | 均 0–20 N |

11 点集中在 `0.0175–0.0425 s` 启动段；最大点 `t=0.0275 s`：`r_cmd_opt=0.106607`、`r_cmd_pinv=0.197352`、`f_cmd_max=11.642 N`、`f_act_max=5.566 N`。

### 2.3 分类

```text
APPLIED_WRENCH_INCONSISTENCY = false
COMMAND_ALLOCATION_SHORTFALL = true
TIME_RELAXED_PHYSICAL_WITNESS = true
strict_witness_including_desired_wrench = false
```

### 2.4 P9.2 / P9.3 / P9.4 重分类要点

- C2 原始 C：任务误差 `0.475600`、姿态 `179.958°`、关节速度 `12.4301 rad/s`、`r_cmd_opt=69.5909`；`NO_WITNESS`，实际注入一致（2.37e-14）。
- C2 平滑 C：RMS `0.081973`、姿态 `49.7962°`、速度 `8.1978 rad/s`、`r_cmd_opt=0.867890`；`NO_WITNESS`。
- C2 原始 D：`r_cmd_opt=1.34e-15`、硬约束全 0，但任务误差 `0.414950`；`NO_WITNESS`，证明“分配可行”不等于“任务成功”。
- B0.25/12 s：旧 `TASK_SUCCESS_ALLOCATION_VIOLATION`，新 `TIME_RELAXED_PHYSICAL_WITNESS + COMMAND_ALLOCATION_SHORTFALL`。
- B0.50/0.75：RMS 虽低，但姿态 `19.127°/18.490°` 超 15°，仍失败。
- C/D/E：与 A 同一 C 轨迹或失败；无见证。
- P9.4 三个代表重放无见证；原 72 次评价 `NO_WITNESS_FOUND` 保留。

> 注：P9.4 中部分重放有 `tau_bias_fn`，包装器捕获点在 bias 之前，`tau_consistency_err` 对这些运行不构成干净 qfrc 审计；不影响 `xfrc` 注入一致性和“无见证”结论。

## 3. P10.2：Task R 语义

实际代码：

```text
joint_track_error_rad = max_j |q_des_j - q_j|
task_error = sqrt(mean_t joint_track_error_rad^2)
task_success = task_error <= 0.12 AND max_t base_attitude <= 15 deg
```

结论：

- 是 **RMS**，不是最大时间误差、不是均值、不是末端误差；
- 计入 `t=0`，不排除启动瞬态；
- 计入三关节，每步先取最大；
- 覆盖完整 3 s/6 周期；
- C2 初始误差 `0.4333148337422221`；严格最大口径下与 `0.12` 起点冲突；RMS 口径下不冲突但 C2 仍失败；
- `C2_original`：RMS `0.475600`、最大 `2.016775`、末态 `0.594322`、姿态 `179.958°`；
- `C2_smooth`：RMS `0.081973`、最大 `0.235639`、姿态 `49.796°`；
- `R-M-q`：RMS `0.069589`、最大 `0.117559`、姿态 `31.1997°`，失败；
- `R-M-q+qd`：RMS `0.458829`、最大 `1.878059`、姿态 `179.3869°`，失败。

## 4. P10.3：12 s 重新验收

- 6 周期完整：`true`；4800 采样；末采样 `11.9975 s`；物理到 `12.0 s`。
- 原 Task R 截止 `3.0 s`；12 s 不是原任务允许截止。
- 实际动态：电机 10.1628 N、力矩 5.0 N·m、速度 6.7373 rad/s、姿态 12.7016°、`|y|` 0.1994 m、离墙 0.0979 m、无接触；全部合法。
- 任务：RMS `0.027407`，`task_success=true`；严格最大 `0.436533`，`strict_max_task_success=false`。
- 分类：`TIME_RELAXED_PHYSICAL_WITNESS` + `COMMAND_ALLOCATION_SHORTFALL`；严格 desired-wrench 见证 false。
- 不得迁移为原 Task R。

## 5. P10.4：Task G 完整操作

| 分项 | 结果 |
|---|---|
| `CONTACT_DWELL_PASS` | true；hold 0.32 s，力 5.0017–5.1998 N |
| `FORCE_TRACKING_PASS` | UNSPECIFIED；10 N 未实现，均值 5.1297 N，误差 -4.8703 N，RMSE 5.5800 N |
| `RETREAT_PASS` | false；最终 4.1975 s 仍 l2 接触，力 4.6876 N |
| `BASE_TARGET_PASS` | UNSPECIFIED；最终误差 0.0182207 m，无任务容差 |
| `FULL_TASK_G_PASS` | FAIL |

- P9.5 的 0.61 s 窗口跨越 hold/retreat；hold 内实际最长 0.32 s。
- 9/9 重复 hold 通过，9/9 完整 Task G 失败；P9.5 的 6/9 保留但只是旧口径。
- soft/nominal/stiff 最大力 `15.19/28.39/51.15 N`；stiff 超 30 N，不安全。
- 时间步 `0.0025/0.00125/0.000625/0.0005` 下最小合格力 `5.0017/5.0019/5.0011/5.0025 N`，稳定在 5 N 附近，但只是仿真敏感性。

## 6. 旧结果与新判定差异表

| 项目 | P9 旧结论 | P10 新判定 | 差异 |
|---|---|---|---|
| 12 s B0.25 | `TASK_SUCCESS_ALLOCATION_VIOLATION` | `TIME_RELAXED_PHYSICAL_WITNESS` + `COMMAND_ALLOCATION_SHORTFALL`；严格 desired-wrench 见证 false | 把物理合法与期望分配不足拆开 |
| Task R | 无见证 | 仍无见证；严格最大口径起点冲突；RMS 口径不冲突但失败 | 语义澄清 |
| Task R-12 | 未单列 | RMS 成功、严格最大失败、非原 Task R | 新独立任务 |
| Task G 主正例 | 0.61 s 窗口；6/9 | hold 0.32 s；`FULL_TASK_G_PASS=FAIL` | 否定完整任务通过 |
| Task G 9 次 | 6/9 | hold 9/9、完整 0/9；旧 6/9 保留 | 旧口径不退，新增完整口径 |
| PX4 | `PX4_NATIVE_BASELINE=false` | 仍 false | 不变；不混称 |
| `certified` | false | false | 不变 |

## 7. 结论与下一阶段

P10 不支持“已经找到新算法贡献”，也不支持“12 s 就是 Task R 成功”或“Task G 已完整完成”。它支持的是：

- 12 s 的实际物理执行合法，但 desired allocation 与电机跟踪有明确 shortfall；
- Task R 原任务在严格最大语义下起点冲突，在 RMS 语义下只是“未被排除的初始瞬态”，仍无正例；
- Task G 只完成 hold 持续接触，退出未完成；
- 对现有成熟方法，剩下的问题是语义、分配/电机动态、接触退出，而不是缺少新方法。

下一阶段 P11 应先锁定任务语义并闭合成熟基线；只有仍留下可复现、可定位且现有方法无法闭合的缺口，才讨论新方法。PX4/Gazebo 原生基线独立推进；MuJoCo 结果不得称为 PX4 验证。

## 8. 交付与验证

本报告及分报告均由 `P10_1_ALLOCATION_AUDIT.json`、`P10_1_12S_STEP_LOG.csv`、`P10_2_TASK_R_SEMANTICS.json`、`P10_3_12S_REACCEPTANCE.json`、`P10_4_TASK_G_AUDIT.json` 的机器结果生成；所有数值均可在对应 JSON/CSV 回读。未修改 P9 文件。

**认证状态：`certified=false`。**
