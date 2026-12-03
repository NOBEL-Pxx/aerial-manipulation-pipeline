# REPRO_ORIGINAL_RESULTS — R0.3 作者原始任务复现

- 记录时间：2026-11-27（UTC+8）
- 运行环境：`am-repro-2004`（Ubuntu 20.04.5，ROS Noetic，Python 3.8.10，torch 2.4.1+cpu）
- 代码版本：`7ea9a0a4c5a338efee1bf97c7f7e3e638e7d0d5d` + `R0-COMPAT-01`
- 运行模式：**PLANNER_ONLY**。启动 `roscore` + `map/desk.py` + `se3_node` + `jps3d`；**没有**启动 `quadrotor_simulator_so3`、`so3_control`、`display_manager`。
- 证据类型：**ORIGINAL_CODE_RUN**；离线指标是对作者发布轨迹的只读采样，不是独立实现。

---

## 1. 结论先行

| 任务 | 轨迹是否生成 | 结果文件 | 可宣称的层级 |
|---|---|---|---|
| `grasp`（基础全身规划） | **是** | 4 段 body + 4 段 arm 轨迹 | 原始代码单任务通过 |
| `lift` | **是** | 3 段 body + 3 段 arm 轨迹 | 原始代码单任务通过 |
| `write` | **否** | 只有优化日志，无 `/trajectory` | 未完成，不可称通过 |
| `pull` | **否** | 只有优化日志，无 `/trajectory` | 未完成，不可称通过 |

因此 R0.3 只能是 **PARTIAL_ORIGINAL_RUN**：`grasp` 与 `lift` 成功；`write` 与 `pull` 在 CPU-only、作者原参数下未在可接受时间内返回。**不能写 `ORIGINAL_CODE_RUNNING`，更不能写 `PAPER_RESULT_REPRODUCED`。**

`write`/`pull` 的失败归因已由 `R0-DIAG-02` 与 `R0-DIAG-03` 完成，详见 `REPRO_WRITE_PULL_ATTRIBUTION.md`：主因是 `OptRelTol1=1e-8` + `max_iterations=0` 的无上限终止条件、`optimize()` 忽略返回码，以及 `write` 的线搜索耗尽（`ret=-1004`）；CPU-only 只是放大器。有限迭代或放宽终止容差都能让两者返回轨迹，但轨迹仍违反速度/角速率/机械臂速度上限，因此原始任务状态不变。

关键限制：默认仓库不是“规划—跟踪—机体动力学”闭环。这里的“成功”仅指**规划器发布了一条轨迹**；不是闭环跟踪成功，不是接触力控制成功，也不是论文实机结果复现。

---

## 2. `grasp` 原始运行

入口：`roslaunch plan_manage run_in_sim_grasp.launch`，未改任务参数。  
超时预算：120 s；`LAUNCH_RC=124` 是因为轨迹发布后 launch 仍存活被 timeout 终止，不是规划失败。

| 指标 | 值 | 口径/备注 |
|---|---|---|
| 轨迹 | 已发布 | `/trajectory` 1,726 bytes；`/trajectory_arm` 1,765 bytes |
| 段数 | 4 | `num_segment=4`，`order=[5,5,5,5]` |
| 段时长 | `[1.3231606539541072, 1.1649736689800771, 0.6409979097547093, 1.749715104973684]` s | 作者发布值 |
| 总时长 | **4.878847337662577 s** | 四段求和 |
| `finish_simulation` | **2591.912846203498** | `/finish_simulation` 的 `std_msgs/Float64`；作者目标函数值，不是论文指标 |
| 规划 wall-clock | **46.3701 s** | `start_epoch=1795774735.975288994` 到 trajectory header `1795774782.345341999`；含节点初始化，非论文“规划时间”定义 |
| body 起点 | `[-3.0, 0.0, 1.2]` | 与 launch `start_x/y/z` 一致 |
| body 终点 | `[3.0, 0.0, 1.2]` | 与 launch `end_x/y/z` 一致；终点误差 `9.16e-16 m` |
| arm 起点 | `[0, 0, -0.06]` | body frame 下的 delta 末端参考 |
| arm 终点 | `[0, 0, -0.06]` | 同上 |
| EE 起点/终点 | `[-3,0,1.14]` / `[3,0,1.14]` | 由 body 位置 + 平飞姿态下的 arm 位置合成 |
| EE 到名义物体中心最近距离 | **0.0400367 m**（t=2.5271 s） | 物体中心 `[0,0,0.6]`；这是“规划末端到名义目标”的几何量，**不是闭环末端位姿误差** |
| 段间连续性 | 位置 `2.71e-15 m`；速度 `3.60e-15 m/s`；加速度 `7.57e-15 m/s²` | 左/右端点代数闭合，数值上连续 |
| body 最大速度 | **2.36836 m/s** | `VelMax=5.0`，未超限 |
| body 最大加速度 | 3.20312 m/s² | 论文未给该任务的加速度上限；仅记录 |
| body 最大 jerk | 14.88999 m/s³ | 仅记录 |
| 推力加速度范围 | 9.12058–10.79164 m/s² | 由 `a + g e_z` 反推；落在 `[3,15]` |
| body 最大角速率 | **1.50483 rad/s** | `BodyRateMax=1.5`；超出 `0.322%`。用姿态有限差分估计，边界值需复核 |
| 最大 roll/pitch/yaw | `0.442° / 18.237° / 0.130°` | 由差分平坦性反推，不是实测姿态 |
| arm 最大速度 | **0.137782 m/s** | `ArmVelMax=0.15`，未超限 |
| arm 最小/最大 z | `-0.195558 / -0.06 m`（body frame） | 末端在机体下方伸展 |
| `/logger` | 空 | 日志明确 `[MANAGE]: No logs to publish!` |

---

## 3. `lift` 原始运行

入口：`roslaunch plan_manage run_in_sim_other.launch task:=lift`，未改任务参数。  
超时预算：45 s；轨迹在预算内发布。

| 指标 | 值 | 口径/备注 |
|---|---|---|
| 轨迹 | 已发布 | `/trajectory` 1,297 bytes；`/trajectory_arm` 1,322 bytes |
| 段数 | 3 | `num_segment=3`，`order=[5,5,5]` |
| 段时长 | `[2.977961965119884, 3.5379249736520215, 5.46939016987583]` s | 作者发布值 |
| 总时长 | **11.985277108647736 s** | 三段求和 |
| `finish_simulation` | **6020.824641548088** | 作者目标函数值 |
| 规划 wall-clock | **10.5564 s** | `start_epoch=1795772941.435442809` 到 header `1795772951.991887659`；节点初始化约 0.67 s，优化约 9.9 s；非论文“规划时间”定义 |
| body 起点 | `[-3.0, 0.0, 1.2]` | 与 `tasks.yaml lift.start_pt` 一致 |
| body 终点 | `[1.0, 0.0, 1.5]` | 与 `lift.end_pt` 一致；误差 `6.28e-16 m` |
| arm 起点/终点 | `[0,0,-0.06]` / `[0,0,-0.06]` | body frame 末端参考 |
| EE 起点/终点 | `[-3,0,1.14]` / `[1,0,1.44]` | 由 body + arm 合成 |
| EE 到名义物体中心最近距离 | **0.189952 m**（t=6.5159 s） | 物体中心 `[0,0,0.6]`；不是闭环误差 |
| 段间连续性 | 位置 `4.24e-15 m`；速度 `4.45e-15 m/s`；加速度 `3.64e-15 m/s²` | 数值闭合 |
| body 最大速度 | **1.01096045 m/s** | `VelMax=1.0`；超出 `1.096%`，为实测轨迹采样值 |
| body 最大加速度 | 0.635838 m/s² | 仅记录 |
| body 最大 jerk | 1.38924 m/s³ | 仅记录 |
| 推力加速度范围 | 9.71418–9.92910 m/s² | 落在 `[3,15]` |
| body 最大角速率 | 0.140567 rad/s | `BodyRateMax=1.5`，未超限 |
| 最大 roll/pitch/yaw | `0.0600° / 3.6742° / 0.0028°` | 差分平坦性反推 |
| arm 最大速度 | **0.0640083 m/s** | `ArmVelMax=0.15`，未超限 |
| arm 最小/最大 z | `-0.233493 / -0.06 m` | body frame |
| `/logger` | 空 | 无日志发布，不是采集脚本失败 |

---

## 4. `write` 未完成

入口：`roslaunch plan_manage run_in_sim_other.launch task:=write`，未改任务参数。  
日志：`R0/results/original/write/launch.log`，76,566 bytes，3,589 条 `cost = ...`。

已确认的运行阶段：

```text
Loaded 6 inter points
Begin path searching
Path published
Begin to optimize the trajectory with MINCO
MINCO setup successfully
set initial done
backward done
Workspace probability model successfully initialized on cpu
cost = 6.20901e+17
... (3,589 条 cost) ...
cost = 1.53643e+07
```

| 项目 | 结果 |
|---|---|
| `/trajectory` | 0 bytes；未发布 |
| `/trajectory_arm` | 0 bytes；未发布 |
| `/finish_simulation` | 0 bytes；未发布 |
| 优化状态 | cost 从 `6.209e17` 降到约 `1.53643e7` 后长时间平台；未见 `MINCO` 完成后的轨迹发布 |
| 预算 | 180 s 预算日志；另一次 500 s 预算运行实际超过 1 h，`se3_node` 约 99% CPU，仍无轨迹，手动终止 |
| 超时返回 | `LAUNCH_RC=124`；随后手动 `pkill -f se3_node`、`pkill -f 'roslaunch plan_manage'`、`pkill -f '/opt/ros/noetic/bin/rostopic'`、`pkill -f 'timeout 500'` |
| 判断 | **UNCONVERGED / NO_TRAJECTORY**；不能称 `write` 通过 |

不能把该失败简单归因于“CPU 慢”而不检查算法/预算：日志显示 cost 已下降多个数量级后在 `~1.54e7` 平台，说明不是早早期算力不足；更可能是第一层带约束优化在该任务上没有达到返回条件。诊断见 5.1：默认 `1e-8` 终止容差 + 无迭代上限是主因，`write` 在限 10000 次时以 `-1004` 线搜索耗尽返回；但返回轨迹仍约束越界，不能称任务通过。

---

## 5. `pull` 未完成

入口：`roslaunch plan_manage run_in_sim_other.launch task:=pull`，未改任务参数。  
实际加载：日志明确 `Loaded 5 inter points`，尽管 `tasks.yaml` 写 `num_points: 4`；代码遍历数组长度，不读 `num_points`。报告必须写“实际 5 个点”。

日志：`R0/results/original/pull/launch.log`，103,475 bytes（最后一次 240 s 运行），6,296 条 `cost = ...`。

| 项目 | 结果 |
|---|---|
| `/trajectory` | 0 bytes；未发布 |
| `/trajectory_arm` | 0 bytes；未发布 |
| `/finish_simulation` | 0 bytes；未发布 |
| 优化状态 | 从 `1.83542e11` 下降，随后多次重启式下降；最终约 `7.13085e3` 平台，未发布轨迹 |
| 预算 | 240 s；`LAUNCH_RC=124` |
| 判断 | **UNCONVERGED / NO_TRAJECTORY**；不能称 `pull` 通过 |

`pull` 的 cost 已降到 `7.1e3`，比 `write` 更接近收敛，但仍未返回；不能据此推断“只差一点”。没有第二层优化开始/结束日志，不能宣称已完成第一层或第二层。

### 5.1 失败归因诊断（不改原始 R0.3 结论）

补充诊断只用于回答“CPU 预算、优化器不返回，还是任务不可行”，不作为原始运行通过：

| 运行 | 迭代策略 | 返回码/迭代数 | 优化耗时 | `cost` | 轨迹 | 约束 |
|---|---|---:|---:|---:|---|---|
| `write` 作者配置 | `AM_MAX_ITER=10000` | `ret=-1004` (`MAXIMUMLINESEARCH`) / 7881 | 594.736 s | `1.48986e7` | 19 段，9.991 s | 速度 +7.141%，角速率 +3.785%，臂速 +0.828% |
| `write` 仅 `OptRelTol1=1e-4` | `AM_MAX_ITER=10000` | `ret=1` (`LBFGS_STOP`) / 700 | 99.036 s | `1.71071e7` | 19 段，9.130 s | 速度 +6.669%，角速率 +5.717%，臂速 +1.424% |
| `pull` 作者配置 | `AM_MAX_ITER=3000` | `ret=-1003` (`MAXIMUMITERATION`) / 3000 | 366.646 s | `7075.88` | 16 段，12.232 s | 速度 +1.105%，角速率 +0.486%，臂速 +0.442% |
| `pull` 仅 `OptRelTol1=1e-4` | `AM_MAX_ITER=10000` | `ret=1` (`LBFGS_STOP`) / 546 | 135.976 s | `8330.54` | 16 段，12.288 s | 速度 +2.118%，角速率 +1.025%，臂速 +0.557% |

结论：默认 `write`/`pull` 不是“CPU 太慢导致永不返回”，而是 `OptRelTol1=1e-8` + 无迭代上限的终止条件；`write` 还遇到线搜索耗尽。两任务的有限迭代轨迹端点精确，但有 `0.44%–7.14%` 的约束越界，不能判任务不可行，也不能判任务可行。原始 R0.3 结果不变：`write`/`pull` 仍是 `UNCONVERGED / NO_TRAJECTORY`。

---

## 6. 未采集/不能声称的指标

| 项目 | 状态 | 原因 |
|---|---|---|
| 闭环末端位姿误差 | **NOT_MEASURED** | 默认 launch 无控制器、无被控对象；只有规划轨迹，不能把“规划末端到目标距离”叫跟踪误差 |
| 实际机身姿态跟踪 | **NOT_MEASURED** | 没有 `so3_control`/动力学仿真；本文的 roll/pitch 是由加速度差分平坦性反推的参考姿态 |
| 关节运动 | **NOT_MEASURED** | `trajectory_arm` 是 delta 末端 3 维位置，不是 3 个主动关节角；URDF 的主动关节 `effort=0, velocity=0`，且无 `<inertial>`，不能直接当关节轨迹/力矩真值 |
| 关节力矩/速度限制 | **NOT_MEASURED** | 未做 delta 逆运动学与关节限幅求值；URDF 只用于显示/初始化 |
| 碰撞安全 | **NOT_EVALUATED** | 没有保存 `/random_complex/global_map` 点云，也没有从轨迹反算最小间隙；JPS 路径存在不等于连续轨迹无碰撞 |
| 求解器失败类型 | **PARTIALLY_CLASSIFIED** | 默认运行无返回；限迭代诊断得到 `write ret=-1004 (MAXIMUMLINESEARCH)`、`pull ret=-1003 (MAXIMUMITERATION)`；不能把原默认运行直接写成某个错误码 |
| 论文代表性图表 | **Table I PARTIALLY_REPRODUCED / Table III NOT_EXECUTED** | Table I 已完成独立重建（20° proposed / 0.30 m ablated），但非作者精确场景；Table III 未执行 |
| 论文 `write`/`pull` 规划时间/末端误差 | **NOT_REPORTED** | 论文没有给出这些逐项数值；不得补造目标值 |
| 真实世界 9 技能 | **NOT_REPRODUCIBLE** | 需要 mocap、PX4、delta 伺服、Jetson 实机；R0 只做规划器 |

---

## 7. 证据文件

| 路径 | 内容 |
|---|---|
| `R0/results/original/grasp/trajectory.yaml` | 1,726 bytes，4 段 body |
| `R0/results/original/grasp/trajectory_arm.yaml` | 1,765 bytes，4 段 arm |
| `R0/results/original/grasp/finish_simulation.yaml` | `data: 2591.912846203498` |
| `R0/results/original/grasp/launch.log` | JPS、MINCO、cost、trajectory published |
| `R0/results/original/grasp/start_epoch.txt` | `1795774735.975288994` |
| `R0/results/original/lift/trajectory.yaml` | 1,297 bytes，3 段 body |
| `R0/results/original/lift/trajectory_arm.yaml` | 1,322 bytes，3 段 arm |
| `R0/results/original/lift/finish_simulation.yaml` | `data: 6020.824641548088` |
| `R0/results/original/lift/launch.log` | 规划成功行，`No logs to publish!` |
| `R0/results/original/write/launch.log` | 3,589 条 cost，无轨迹 |
| `R0/results/original/pull/launch.log` | 6,296 条 cost，`Loaded 5 inter points`，无轨迹 |
| `R0/results/analysis/grasp_metrics.json` | 离线采样指标 |
| `R0/results/analysis/lift_metrics.json` | 离线采样指标 |
| `R0/analysis/eval_task_traj.py` | 只读采样脚本；系数幂次与 `normalizePosCoeffMat` 对齐 |

---

## 8. R0.3 验收

- `grasp`：**ORIGINAL_TASK_RUN_SUCCESS（planner-only）**
- `lift`：**ORIGINAL_TASK_RUN_SUCCESS（planner-only）**
- `write`：**ORIGINAL_TASK_RUN_UNCONVERGED**
- `pull`：**ORIGINAL_TASK_RUN_UNCONVERGED**
- 全任务：**PARTIAL**，不满足 `Level 1` 的“原作者代码能够运行原任务”整体要求。

即使把 `grasp`+`lift` 视为部分成功，也只是规划器层面；没有闭环跟踪，不能升级到 `Level 2`。

---

## 9. R0.4 补充：Table I 与连续时间三态

- Table I 独立重建：`R0/reports/REPRO_TABLE_I.md`；状态 `PARTIALLY_REPRODUCED_INDEPENDENT_EXPERIMENT_RECONSTRUCTION`。
- Table I proposed 20°：cost `3140.22`，EE–object `0.040385 m`，active-pair 覆盖率 `94.573%`；两阶段 `ret=-1004`；body rate `1.51237`、arm `0.150113` 超限。
- Table I true hollow ablated（20°，0.30 m 法向平移 + 删除非 active 目标多面体）：cost `83910.8`，EE–object `0.385317 m`，全 SFC 覆盖率 `28.778%`（论文 `27.1%`，`+1.678 pp`），目标点不在任何最终多面体内（`remaining_target_cover=0`）；两阶段 `ret=1`；连续时间 body rate `1.510426` 超 0.695%，arm `0.114654` 通过。旧单纯 0.30 m 平移结果 `38880.3 / 0.216782 / 98.738%` 仅保留为历史对照。
- 连续时间审计：`R0/reports/REPRO_CONTINUOUS_TIME.md` 与 `R0/reports/continuous_time_audit/continuous_time_audit.json`。
- 原始 `grasp`/`lift` 仍分别为 body rate / body speed 超限；原始 `write`/`pull` 仍无轨迹。
- 因此 `ORIGINAL_TASK_FEASIBILITY_STATUS = NO_FULLY_FEASIBLE_ORIGINAL_TASK`，`TABLE_III_REPLICATION_STATUS = NOT_EXECUTED`，`TABLE_II_IL_STATUS = BLOCKED_NO_CHECKPOINT_DATA_STRIKE_CONFIG`。

