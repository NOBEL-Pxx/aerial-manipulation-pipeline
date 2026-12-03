# REPRO_CONTINUOUS_TIME — 连续时间约束审计

- 记录时间：2026-11-27（UTC+8）
- 对象：R0.3 原始 `grasp/lift/write/pull` 发布轨迹与 Table I proposed/ablated 轨迹
- 方法：重新读取 `trajectory.yaml` / `trajectory_arm.yaml` 的 5 次多项式系数，按 20,000 点/段重采样（R0.3 `eval_task_traj.py` 为 5,000 点/段），独立计算速度、角速率、臂速、推力与 EE 速度；同时从 `launch.log` 提取 LBFGS 返回码。
- 产物：`R0/reports/continuous_time_audit/continuous_time_audit.json`；脚本 `R0/analysis/audit_continuous_time.py`；EE 台面间隙另见 `R0/reports/continuous_time_audit/table1_ee_plane_clearance.json`。

---

## 1. 三态定义

| 状态 | 判据 |
|---|---|
| `TRAJECTORY_PUBLISHED` | `trajectory.yaml` 与 `trajectory_arm.yaml` 均非空、可解析、段数一致 |
| `OPTIMIZER_RETURN_OK` | `launch.log` 两阶段 `ret` 均为 `1`；无 `[DIAG]` 时记 `NOT_REPORTED`，不得推测成功 |
| `TRAJECTORY_FEASIBLE` | 机体速度/角速率、臂速、推力、Delta 臂长必要条件全部通过；碰撞/工作空间完整检查未做时最多记 `UNVERIFIED` |

`TRAJECTORY_PUBLISHED`、`OPTIMIZER_RETURN_OK`、`TRAJECTORY_FEASIBLE` 是三个独立状态；发布轨迹不等于求解器正常返回，也不等于约束满足。

---

## 2. 结果

| 运行 | `TRAJECTORY_PUBLISHED` | `OPTIMIZER_RETURN_OK` | `TRAJECTORY_FEASIBLE` | 主要违反 |
|---|---|---|---|---|
| `original/grasp` | true | `NOT_REPORTED` | **false** | body rate `1.50531 > 1.5` |
| `original/lift` | true | `NOT_REPORTED` | **false** | body speed `1.01096 > 1.0` |
| `original/write` | **false** | `NOT_REPORTED` | `NO_TRAJECTORY` | 默认无轨迹 |
| `original/pull` | **false** | `NOT_REPORTED` | `NO_TRAJECTORY` | 默认无轨迹 |
| `table1/active_tilt20` | true | **false**（两阶段 `-1004`） | **false** | body rate `1.51237`；arm `0.150113` |
| `table1/ablated030_tilt20` | true | true（两阶段 `1`） | **false** | body rate `1.51563`；arm `0.150278` |

### 2.1 `original/grasp`

- 4 段，`4.878847 s`；body max speed `2.368356 m/s`（上限 5，通过）；body max rate `1.505307 rad/s`（上限 1.5，超 0.354%）；arm max speed `0.137782 m/s`（通过）。
- 原始 `launch.log` 没有 `[DIAG] phase* ret=`，因此 `OPTIMIZER_RETURN_OK=NOT_REPORTED`；代码 `optimize()` 不检查返回码这一事实见 `REPRO_WRITE_PULL_ATTRIBUTION.md`。
- 结论：轨迹已发布，但角速率超限，不能称 `TRAJECTORY_FEASIBLE`。

### 2.2 `original/lift`

- 3 段，`11.985277 s`；body max speed `1.010960 m/s`（上限 1.0，超 1.096%）；body max rate `0.140608 rad/s`（通过）；arm max speed `0.064008 m/s`（通过）。
- `OPTIMIZER_RETURN_OK=NOT_REPORTED`。
- 结论：轨迹已发布，但速度超限，不能称 `TRAJECTORY_FEASIBLE`。

### 2.3 `original/write` / `original/pull`

- 两个 `trajectory.yaml` 均为 0 bytes；`TRAJECTORY_PUBLISHED=false`，不进入连续时间审计。
- 诊断分支（限迭代/容差）另有轨迹，但属于 `DIAGNOSTIC_ONLY`，见 `REPRO_WRITE_PULL_ATTRIBUTION.md`；本表不把它们混入原始运行。

### 2.4 `table1/active_tilt20`

- 4 段，`5.672081 s`；body max speed `2.300062 m/s`（通过）；body max rate `1.512369 rad/s`（超 0.825%）；arm max speed `0.150113 m/s`（超 0.075%）；thrust `9.5207–11.2145 m/s²`（通过）。
- `launch.log`：`phase1 ret=-1004`、`phase2 ret=-1004`；`Final cost=3140.22`。
- `OPTIMIZER_RETURN_OK=false`；`TRAJECTORY_FEASIBLE=false`。这正是 Table I proposed 不能升级为“收敛复现”的直接原因。

### 2.5 `table1/ablated030_tilt20`（历史分支，旧主口径）

- body max speed `2.556707 m/s`（通过）；body max rate `1.515632 rad/s`（超 1.042%）；arm max speed `0.150278 m/s`（超 0.185%）。
- `launch.log`：`phase1 ret=1`、`phase2 ret=1`；`Final cost=38880.3`。
- `OPTIMIZER_RETURN_OK=true`；`TRAJECTORY_FEASIBLE=false`。

### 2.6 `table1/truehollow030_tilt20`（当前 Table I ablated 主口径）

- 4 段，`6.038515 s`；body max speed `2.429158 m/s`（通过）；body max rate `1.510426 rad/s`（超 0.695%）；arm max speed `0.114654 m/s`（通过）；thrust `8.4460–12.1776 m/s²`（通过）。
- `launch.log`：`phase1 ret=1`、`phase2 ret=1`；`Final cost=83910.8`；`remaining_target_cover=0`。
- `OPTIMIZER_RETURN_OK=true`；`TRAJECTORY_FEASIBLE=false`，唯一失败检查是 `body_rate_ok`。
- EE 到捕获台面点云的最小间隙 `0.384498 m @ 2.9359 s`；这只是 EE 点对点云，不是全机体胶囊扫掠。

---

## 3. 地图间隙

Table I 场景捕获了 `/global_map`；当前审计只计算“EE 点到拟合台面”的间隙，不含机体/螺旋桨/臂杆胶囊扫掠，不能替代全轨迹碰撞检查。

| 场景 | EE 到台面最小间隙 | 时间 | 状态 |
|---|---:|---:|---|
| proposed 20° | `0.096357 m` | `3.0155 s` | `EE_PLANE_CLEARANCE_ONLY` |
| ablated 0.30（旧） | `0.179168 m` | `2.9466 s` | `EE_PLANE_CLEARANCE_ONLY` |
| true hollow 0.30（当前） | `0.384498 m`（EE 到点云） | `2.9359 s` | `EE_ONLY` |

原始 `grasp/lift/write/pull` 未保存地图，`clearance=NOT_EVALUATED`。

---

## 4. 解释与限制

- 角速率是采用与 R0.3 相同的 flat attitude 定义、在 20k/段采样下重算的数值最大值；`grasp` 的 `1.5053` 与 `1.5048` 的差异来自采样密度，二者都超过 1.5，因此超限结论稳定。
- `lift` 的 `1.01096` 超过 1.0，与 `REPRO_ORIGINAL_RESULTS.md` 的 R0.3 值一致；不是采样伪差。
- `TRAJECTORY_FEASIBLE=false` 只表示至少一个已检查的连续时间约束违反；它不表示“碰撞已确认”，碰撞仍是 `NOT_EVALUATED`。
- `trajectory_arm` 只有 Delta 末端 3 平移，不是主动关节角；未做逆解，因此关节力矩/关节限幅仍 `NOT_EVALUATED`。
- `arm_workspace_norm_ok` 只是 `||p_arm|| <= 0.26 m` 的必要条件，不是完整工作空间证明。

---

## 5. 结论

```text
ORIGINAL_TASK_FEASIBILITY_STATUS = NO_FULLY_FEASIBLE_ORIGINAL_TASK
```

- `grasp`、`lift` 有发布轨迹，但分别违反 body rate / body speed；
- `write`、`pull` 原始默认无轨迹；
- Table I proposed 有接近论文的 cost/距离，但 `ret=-1004` 且 body rate/arm 超限；
- Table I true hollow ablated 返回正常、全 SFC 覆盖率 `28.778%`，连续时间重采样 body rate `1.510426 rad/s` 仍超 `1.5` 上限 `0.695%`，因此 `TRAJECTORY_FEASIBLE=false`；EE 到台面点云间隙 `0.384498 m` 只是单点检查；
- 旧 0.30 m 平移分支的 all-SFC 覆盖率 `98.738%` 只作为历史对照。

因此，当前任何“任务已闭环可行”的说法都不成立；只能声明“规划器在部分任务上发布了轨迹”。
