# P10.5｜科学结论门控与下一阶段路线

**状态：** P10.1–P10.4 均已完成；结论门控仅基于已审计证据。`certified=false`；不新增控制器，不提前声明算法创新。

## 1. 四个门控问题的直接回答

### Q1：12 s 慢速轨迹究竟是物理可行，还是控制器存在期望分配不足？

**两者同时成立，但层级不同。**

- **实际物理执行可行：** 实际推力 0–20 N 合法；`xfrc_applied` 与实际 `A f_actual` 一致到 `6.64e-15`；`qfrc_applied` 一致；无额外机身力/关节力；姿态 12.7016°、关节速度 6.7373 rad/s、基座 `|y|` 0.1994 m、离墙 0.0979 m、无接触。
- **期望分配不完整：** 启动段 11 个采样点的 `r_cmd_opt > 1e-3`，最大 `0.106607`；控制器命令也在同样 11 点偏离期望，最大 `0.197352`。
- **实际到期望的差异主要不是注入错误：** `r_actual_des` 在 4778 点超过 `1e-3`，最大 `0.981876`，来自一阶电机滞后/命令跟踪，而不是 MuJoCo 注入了错误的 wrench。
- **严格 desired-wrench 见证不成立：** 11 点期望不可分配，因此 `strict_witness_including_desired_wrench=false`。

因此准确结论是：

> **12 s 是一条实际物理合法、按实际 RMS 任务口径成功的 `Task R-12`；它不是“完整 desired-wrench 见证”，也不是原 3 s Task R 的见证。** 不能把它说成“物理不可行”，也不能把它说成“控制器完全实现了期望 wrench”。

### Q2：原始 Task R 是否从初始时刻就与严格跟踪要求冲突？

**取决于“0.12 rad”的语义；文本本身没有定义。**

- 若按**全时域最大误差**：`initial_reference_error=0.4333148337422221 > 0.12`，原 Task R 从 `t=0` 即冲突；不是控制器跑坏，而是任务谓词与初态不相容。
- 若按**实际代码的 RMS**：不构成逻辑不可能；初始瞬态被 1200 个采样平均稀释，但未被排除。C2 原始 RMS `0.47559965783351416` 仍失败，平滑 C 的 RMS `0.081973` 也因姿态 `49.796°` 失败。
- 新建的 `R-M-q` 只匹配初始位置：RMS `0.069589`、最大 `0.117559`，但姿态 `31.1997°` 仍失败；`R-M-q+qd` 更差（RMS `0.458829`、姿态 `179.3869°`）。

因此：

> **原 Task R 在严格最大口径下起点即冲突；在 RMS 口径下不冲突，但仍无正例。匹配初态位置不能解决姿态/自由基座耦合，Task R 仍无见证。**

### Q3：Task G 是否已经真正完成接近、保持与撤离全过程？

**没有。**

- `CONTACT_DWELL_PASS=true`：hold 内最长连续 5–30 N 窗口 **0.32 s**（128 采样，`3.48–3.7975 s`，力 `5.0017–5.1998 N`）。
- `FORCE_TRACKING_PASS=UNSPECIFIED`：10 N 目标未实现；hold 接触段均值 `5.1297 N`，平均误差 `-4.8703 N`，MAE `5.3997 N`，RMSE `5.5800 N`。
- `RETREAT_PASS=false`：最终 `4.1975 s` 仍有 l2 接触，最终力 `4.6876 N`；接触未解除。
- `BASE_TARGET_PASS=UNSPECIFIED`：最终基座误差 `0.0182207 m`，原任务未规定基座容差。
- `FULL_TASK_G_PASS=FAIL`；9/9 重复的 hold 均通过，但 9/9 完整 Task G 均失败。
- P9.5 的 `6/9` 保留，但它是旧的 dwell/safety 口径，不是完整 Task G 正例。

因此：

> **Task G 只完成了“接近—建立接触—hold 持续接触”；没有完成“撤离”，也没有 10 N 力跟踪。现有 6/9 不能升级为完整 Task G 正例。**

### Q4：对现有成熟方法而言，还剩下哪个经过证据支持、尚未解决的问题？

不是泛泛的“控制很难”，而是三个可定位的缺口：

1. **期望 wrench 在启动段不可完整分配，且命令/电机跟踪没有补足。**
   12 s 的 11 个 QP 点、`r_cmd_pinv=0.197`、`r_actual_des=0.982` 是证据；但实际物理合法，所以问题是“分配 + 电机动态跟踪”，不是“物理违约”。

2. **分配可行仍可能任务失败。**
   C2 原始 D 的 `r_cmd_opt=1.34e-15`、硬约束全 0，但任务误差 `0.414950`。这说明只修分配器不够；任务层跟踪/姿态耦合仍是独立问题。

3. **接触退出与力跟踪没有被任务闭环解决。**
   Task G 的 hold 0.32 s 通过、10 N 跟踪未实现、retreat 结束时仍接触，说明从“保持接触”到“按目标力保持并干净退出”还有明确缺口。

对于现有成熟方法，**尚未解决的问题不是“缺少一个新算法”，而是：任务语义未锁定 + 期望分配/电机动态跟踪不完整 + 接触退出未完成。** 在这些问题被基线方法逐项闭合前，不能把新的方法研究当作合理下一步。

## 2. 旧结论与新判定差异

| 项目 | P9 旧结论 | P10 新判定 | 是否改变 |
|---|---|---|---|
| 12 s B0.25 | `TASK_SUCCESS_ALLOCATION_VIOLATION` | `TIME_RELAXED_PHYSICAL_WITNESS` + `COMMAND_ALLOCATION_SHORTFALL`；严格 desired-wrench 见证 false | 分类细化，不把分配残差等同物理违约 |
| Task R 原任务 | 无见证 | 仍无见证；严格最大口径起点冲突，RMS 口径不冲突但失败 | 语义澄清，不新增成功 |
| Task R-12 | 未单列 | 单独任务；RMS 成功，严格最大失败 | 不迁移为 Task R |
| Task G 主正例 | dwell 窗口 0.61 s；6/9 安全/任务正例 | hold 窗口 0.32 s；`CONTACT_DWELL_PASS=true`；`RETREAT_PASS=false`；`FULL_TASK_G_PASS=FAIL` | 否定“完整 Task G 已通过” |
| Task G 9 次重复 | 6/9 | hold 9/9，完整 Task G 0/9；P9 的 6/9 保留为旧口径 | 不覆盖历史，只补充完整任务口径 |
| PX4 原生基线 | `PX4_NATIVE_BASELINE=false` | 仍 false；不以缺少 PX4 否定 MuJoCo 理论研究，也不把 MuJoCo 称为 PX4 验证 | 不变 |
| 认证 | `certified=false` | 仍 `false` | 不变 |

## 3. 下一阶段路线决策

**决策：暂停“新方法/新算法”研究，先做 P11 语义锁定与成熟基线闭合。**

P11 的最小范围（不新增控制器）：

1. **任务语义锁定**
   - Task R 明确 RMS 还是全时域最大；若保留 RMS，必须同时报告 `max_reference_error`；
   - 明确是否允许启动过渡；若允许，需给出独立的时间窗与理由；
   - Task G 明确基座容差、10 N 跟踪容差、hold 起止与退出判据。
2. **成熟基线闭合**
   - 在同一语义下复跑现有 C 模式与 D 模式；
   - 分离记录 desired allocation、command、actual thrust、motor lag；
   - 不以 `r_cmd_opt=0` 单独判定任务成功。
3. **接触退出专项**
   - 只审计现有 Task G 参数的退出阶段，定位“最终仍接触”的原因；
   - 不通过放宽 5 N 下界或缩短 hold 制造通过。
4. **PX4/Gazebo 原生基线独立推进**
   - 继续作为独立轨道；
   - 在未取得原生 PX4 证据前，`PX4_NATIVE_BASELINE=false`；
   - MuJoCo 结果只能称 MuJoCo 原型审计，不能称 PX4 验证。

只有在 P11 的语义锁定与成熟基线仍留下**可复现、可定位、且现有方法无法闭合**的缺口后，才值得讨论新方法；届时也必须先给出可检验的假设、对照与失败条件，不能提前声明创新。

## 4. 认证状态

```text
certified = false
reason = 尚无明确的认证定义与对应证据；P10 只完成审计与重分类
```

本报告不把“任务层 RMS 成功”写成“认证成功”，也不把“实际物理合法”写成“完整 desired-wrench 见证”。

## 5. 证据文件

- `reports/P10_1_ALLOCATION_AUDIT.json`
- `reports/P10_1_ALLOCATION_AUDIT.md`
- `reports/P10_2_TASK_R_SEMANTICS.json`
- `reports/P10_2_TASK_R_SEMANTICS.md`
- `reports/P10_3_12S_REACCEPTANCE.json`
- `reports/P10_3_12S_REACCEPTANCE.md`
- `reports/P10_4_TASK_G_AUDIT.json`
- `reports/P10_4_TASK_G_AUDIT.md`
