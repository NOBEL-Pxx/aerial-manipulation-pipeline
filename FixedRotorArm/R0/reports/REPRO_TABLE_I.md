# REPRO_TABLE_I — Active Polyhedron Generation 独立重建

- 记录时间：2026-11-27（UTC+8）
- 论文：`Whole-Body Integrated Motion Planning for Aerial Manipulators`，IEEE T-RO 2025，DOI `10.1109/TRO.2025.3626619`
- 代码：`SYSU-HILAB/am-planner`，commit `7ea9a0a4c5a338efee1bf97c7f7e3e638e7d0d5d`
- **结论：`TABLE_I_REPLICATION_STATUS = PARTIALLY_REPRODUCED_INDEPENDENT_EXPERIMENT_RECONSTRUCTION`**
- 证据类型：作者原始代码 + 独立重建场景；**没有修改作者原始仓库**，消融实验在独立副本 `/root/am-planner-ablated` 与 `/root/am-planner-hollow030` 中完成。
- 当前 ablated 主口径：`TRUE_TARGET_EXCLUSION_HOLLOW`（0.30 m 平移 + 删除所有非 active 且包含目标点的标准多面体）；旧的单纯 0.30 m 平移结果只保留为历史对照。

> **R1 更新（2026-11-28，最终）**：Table I 已转为 A/B/C 公平消融，并完成 20/30/40° 共九次运行。九次运行均无有效成功样本；Active Generation 的覆盖率在三个倾角均低于原始 SFC A，且高覆盖率不对应更低航路点误差。按 R1.6 已**停止 Table I 数值拟合**，本文件以下内容保留为 R0.4 历史记录。`true_hollow030` 现正式命名为 `TARGET_AWARE_CORRIDOR_REMOVAL_DIAGNOSTIC`，不再作为 ablated 主口径，也不是作者 Figure 8(b) 的忠实复现。最终报告见 `R0/R1/reports/R1_FINAL_REPORT.md`，冻结清单见 `R0/R1/frozen/FROZEN_MANIFEST.json`。

---

## 1. 为什么是“独立重建”

论文正文只给出“inclined surface grasping”与三档配置 (1) 原方法、(2) 手工把两个多面体交集约束到斜面上方、(3) proposed active generation；**没有给出 Table I 单次实验的倾斜角、初始位置、目标点坐标、SFC 参数或 ablated 几何的精确构造**。仓库也没有 ablated SFC 分支。

因此本轮：

- 以作者 `grasp` 任务为骨架，固定 `misc/grasp.yaml`、`run_in_sim` 参数、`overlap=5`、`PlatformR=1`、`PolyhedronBox=[1.5,1.5,1.0]`、`MaxLengthLine=1.5`、`MapHeight=4.0`；
- 只重建 `desk.py` 的倾斜台面与目标点；
- 对 20°/30°/40° 三个角度做同配置扫描，记录全部结果，不隐去不合的值；
- 把 proposed 与 ablated 都标为 `INDEPENDENT_EXPERIMENT_RECONSTRUCTION`，不声称“精确复现论文 Table I”。

### 1.1 场景参数

| 项 | proposed 运行 | ablated 运行 |
|---|---|---|
| 倾角 | 20° about world x | 20° about world x |
| 四元数 `(w,x,y,z)` | `0.9848077530, 0.1736481777, 0, 0` | 同左 |
| 目标点 `object_p` | `[0,0,0.6]` | `[0,0,0.6]` |
| `object_height` | `0.1` | `0.1` |
| start / end | `[-3,0,1.2]` / `[3,0,1.2]` | 同左 |
| 初始位置来源 | 作者 `grasp` launch 固定值，不是论文训练数据的 1.5–3.0 m 环带随机采样 | 同左 |
| 任务配置 | `misc/grasp.yaml` | 同左 |
| SFC | 作者 active generation | 同一 active generation，生成后把 active 两多面体沿表面法向平移 `0.30 m`，并删除所有“非 active 且包含目标点”的标准多面体；目标点最终不在任何多面体内 |
| 代码 | WSL `/root/am-planner` 原始 | WSL `/root/am-planner-hollow030` 独立副本 |

`grasp` 会在目标点上方产生约 0.15 m 的机体 waypoint 偏移；该偏移由作者 `PathSearching()` 的 `pt2 = pt2 + 0.15 * zd` 产生，而不是论文单独给出的 Table I 参数。本文利用率按论文“target point 周围 0.5 m 球体”取目标点 `[0,0,0.6]` 为主口径，并列报告其它口径。

---

## 2. 运行与数值

### 2.1 proposed（20°）

日志：

- `Final cost: 3140.22`
- `phase1 ret=-1004 iter=365`
- `phase2 ret=-1004 iter=29523`
- 轨迹：4 段，`5.67208085473839 s`；端点残差 `1.99e-15 m`（到 `[3,0,1.2]`）
- 最近 EE–object：`0.0403849298600027 m @ 3.003821689040183 s`
- body max vel `2.30006193 m/s`（上限 5，通过）
- body max rate `1.51236914 rad/s`（上限 1.5，**超 0.825%**）
- arm max vel `0.15011311 m/s`（上限 0.15，**超 0.075%**）
- thrust `9.520746–11.214472 m/s²`（通过 `[3,15]`）
- `Optimization time usage: 15784.6 ms`

利用率（捕获 `/visualization/polyhedra1`，半空间 `n·(x-p) <= 0` 判定）：

| 口径 | proposed |
|---|---:|
| 0.5 m 球内全部 free space | 69.098% |
| 球内 free 且 `z>=0.5` | 85.270% |
| 球内 free 且在斜面上方 | 90.404% |
| 球内 free、斜面上方、台面 footprint 内 | **94.573%** |

### 2.2 旧 ablated（20°，仅法向平移 0.30 m，历史对照）

日志：

- `Final cost: 38880.3`
- `phase1 ret=1 iter=1312`
- `phase2 ret=1 iter=32256`
- 轨迹：见 `trajectory.yaml`
- 最近 EE–object：`0.216781580644886 m`
- body max vel `2.55670746 m/s`（上限 5，通过）
- body max rate `1.51563234 rad/s`（上限 1.5，**超 1.04%**）
- arm max vel `0.15027753 m/s`（上限 0.15，**超 0.185%**）

利用率：

| 口径 | ablated |
|---|---:|
| 0.5 m 球内全部 free space | 17.111% |
| 球内 free 且 `z>=0.5` | 21.115% |
| 球内 free 且在斜面上方 | 22.492% |
| 球内 free、斜面上方、台面 footprint 内 | **28.778%** |

**旧 0.30 m 平移分支的关键限制：**若把“该约束点插入的两个 active 多面体”之外的普通 SFC 多面体也算入，ablated 的球内覆盖率是 **98.738%**。原因是主循环仍生成了一个包含目标点的标准长条多面体（captured poly 3），它把平移后的 active 多面体留下的 hollow 重新盖住了。因此旧分支的 28.778% 只能解释为“active pair 局部覆盖率”，不能声称“整个 SFC 在 ablated 场景下只有 27.1%”；该缺陷已由 2.5 节 true hollow 分支解除。

### 2.3 角度扫描（proposed）

| 倾角 | final cost | EE–object 距离 | body rate | arm vel | 利用率（footprint/above surface，active pair） |
|---:|---:|---:|---:|---:|---:|
| 20° | 3140.22 | 0.040385 | 1.51237 | 0.15011 | 94.573% |
| 30° | 72380.6 | 0.046340 | 1.61137 | 0.15051 | 93.737% |
| 40° | 315144.4 | 0.214173 | 1.61719 | 0.13858 | 94.222% |

20° 的 cost 与论文 Proposed `3.54e3` 最接近，但这是三个角度的扫描结果，不是论文给出的角度；不能把“20°”写成作者参数。

### 2.4 旧 ablated 偏移敏感性（20°，仅平移，历史对照）

| 法向偏移 | final cost | EE–object 距离 | active pair 利用率（footprint/above surface） | all SFC 利用率 |
|---:|---:|---:|---:|---:|
| 0.20 m | 273251 | 0.130169 | 50.151% | 98.738% |
| 0.30 m | 38880.3 | 0.216782 | 28.778% | 98.738% |
| 0.35 m | 5184.1 | 0.371968 | 19.436% | 98.738% |

偏移量是本轮独立选择的，不是作者参数；三个值都列出，避免把某一个偏移当成“作者真实 ablated 几何”。

### 2.5 true hollow（0.30 m 平移 + 删除标准目标多面体）

旧 0.30 m 平移分支保留了主循环生成的标准长条多面体，目标点仍被该多面体覆盖，因此全 SFC 覆盖率是 98.738%。本轮在 `/root/am-planner-hollow030` 上同时启用两个独立重建补丁：

- `Table1AblatedOffset=0.30`：active 两多面体沿表面法向平移；
- `Table1AblatedDeleteTargetPoly=true`：SFC 生成并加上 `z<=MapHeight`、`z>=0.5` 两个半平面后，删除所有“非 active 且 `poly.inside(target)`”的多面体；保留的多面体若仍包含目标，追加 `z >= target_z + 0.05` 半平面兜底；同步重映射 active 索引。

20° 场景日志：

```text
[TABLE1_ABLATED] shifted 1 active polyhedra by 0.300 m along surface normal
[TABLE1_HOLLOW] delete non-active poly 3 because it covers target
[TABLE1_HOLLOW] deleted 1 non-active target-covering polys; targets=1 remaining_target_cover=0
[SE3_PLANNER]: The inter point is in the polyhedron 1 and 2 !
[DIAG] phase1 ret=1 iter=1659 fx=84110.1 max_iter=0
[DIAG] phase2 ret=1 iter=32010 fx=83910.8 max_iter=0
Optimization time usage: 16088.6 ms
Final cost: 83910.8
```

注意：日志里的 `polyhedron 1 and 2` 是 1-based 打印；捕获 JSON 中 active 索引是 0、1。删除后只剩 4 个多面体，目标点在每个多面体上的最大半空间余量分别为 `1.034554`、`0.308169`、`0.246941`、`0.348675`，全部 `>0`，即**目标点不在任何最终多面体内**。

轨迹指标（离散 `eval_task_traj` + 连续 20k/段审计）：

| Metric | true hollow |
|---|---:|
| final cost | `83910.8` |
| 段数 / 总时长 | 4 / `6.038515 s` |
| 最近 EE–object | `0.385317 m @ 2.809516 s` |
| body max vel | `2.429158 m/s`（上限 5，通过） |
| body max rate（离散 `eval_task_traj`） | `1.510110 rad/s`（上限 1.5，**超 0.674%**） |
| body max rate（连续 20k/段） | `1.510426 rad/s`（上限 1.5，**超 0.695%**） |
| arm max vel | `0.114654 m/s`（上限 0.15，通过） |
| thrust | `8.446010–12.177617 m/s²`（通过 `[3,15]`） |
| 两阶段返回 | `ret=1` / `ret=1` |
| EE 到台面点云最小间隙 | `0.384498 m @ 2.9359 s`（仅 EE 单点，不是全机体碰撞） |

覆盖率（同一 0.5 m 球、同一拟合台面；`table1_utilization.py` 现已支持第三个参数显式指定 active ids，本场景用 `0,1`，不再依赖旧的 `[1,2]` 固定索引）：

| 口径 | true hollow |
|---|---:|
| 球内全部 free space | 23.461% |
| 球内 free 且 `z>=0.5` | 28.952% |
| 球内 free 且在斜面上方 | 29.614% |
| 球内 free、斜面上方、台面 footprint 内（**全 SFC**） | **28.778%** |
| 实际 active pair `[0,1]`，同上 footprint 口径 | 21.514% |
| 目标点是否在任何多面体内 | **否** |

这一步才真正满足“目标点不被任何最终 SFC 多面体覆盖”的 hollow 语义：全 SFC 覆盖率从旧分支的 98.738% 降到 28.778%，与论文 Ablated 的 27.1% 相差 `+1.678 pp`。但论文的 27.1% 不是本轮场景参数下必然出现的数；`28.778%` 仍是独立重建值，不能升级为精确复现。

本轮仍保留了 2 个不覆盖目标的 non-active 多面体，它们对全 SFC footprint 口径贡献约 `7.264 pp`；如果采用只保留 active pair 的更严格 hollow，覆盖率会降到 `21.514%`，但尚未重跑优化器，不能直接替换当前结果。

---

## 3. 与论文 Table I 的逐项比较

论文值：

| Method | Utilization (%) | Final Cost | Distance (m) |
|---|---:|---:|---:|
| Ablated | 27.1 | 9.51e5 | 0.267 |
| Proposed | 100.0 | 3.54e3 | 0.027 |

本轮独立重建：

| Metric | Paper proposed | This run proposed | Δ | Paper ablated | This run ablated | Δ |
|---|---:|---:|---:|---:|---:|---:|
| Utilization（footprint/above surface；ablated 为 full SFC） | 100.0% | 94.573% | -5.427 pp | 27.1% | 28.778% | +1.678 pp |
| Final cost | 3.54e3 | 3.14022e3 | -11.3% | 9.51e5 | 8.39108e4 | -91.2% |
| Distance (m) | 0.027 | 0.040385 | +0.013385 | 0.267 | 0.385317 | +0.118317 |

**可以说的：**

- proposed 的绝对 cost 与论文同量级，距离与利用率也接近；true hollow ablated 的全 SFC 利用率 `28.778%` 与论文 `27.1%` 相差 `+1.678 pp`，这是第一次让整张 SFC 而不只是 active pair 接近论文值。
- proposed 与 ablated 的“方向性差异”存在：proposed cost 约为 ablated 的 1/26.7；论文为 1/269。方向一致、倍率不一致。
- true hollow 的目标点确实不在任何最终多面体内（4 个多面体的目标半空间余量全部 `>0`，日志 `remaining_target_cover=0`）。

**不能说的：**

- 不能声称“Table I 已精确复现”；
- 不能声称“我们的 proposed 优于作者”；
- 不能把 20°、0.30 m 偏移、删除多面体规则当作论文参数或作者 Figure 8(b) 原始实现；
- 不能把 `28.778%` 写成论文的 `27.1%`；它只差 `1.678 pp`，但仍是独立场景的数值；
- 不能把 `ret=1` 写成轨迹可行：连续时间 body max rate `1.510426 rad/s` 仍超 `1.5` 上限 `0.695%`，`TRAJECTORY_FEASIBLE=false`。

---

## 4. 三个独立状态（proposed / ablated）

| 状态 | proposed 20° | ablated true hollow（0.30 m + 删除目标多面体） |
|---|---|---|
| `TRAJECTORY_PUBLISHED` | true | true |
| `OPTIMIZER_RETURN_OK` | **false**（`ret=-1004`，线搜索耗尽） | **true**（两阶段 `ret=1`） |
| `TRAJECTORY_FEASIBLE` | **false**（body rate +0.825%，arm +0.075%） | **false**（连续时间 body rate +0.695%，arm 通过） |

`OPTIMIZER_RETURN_OK` 与 `TRAJECTORY_FEASIBLE` 必须分开：proposed 的 cost 接近论文，但求解器返回 `-1004`；true hollow ablated 返回 `1`，且 arm 速度已通过，但连续时间 body 角速率仍轻微超限。旧 0.30 m 平移分支的三态仅作为历史对照保留，不再作为 Table I ablated 的主口径。

true hollow 的 `TRAJECTORY_FEASIBLE=false` 已由 `audit_continuous_time.py` 的 20k/段重采样确认，唯一失败检查是 `body_rate_ok`；EE 到台面点云间隙 `0.384498 m` 只是 EE 单点，不是全机体胶囊扫掠。

---

## 5. 复现命令与文件

Windows 侧新增/使用：

- `R0/env/launch/grasp_tilt20.launch`
- `R0/env/launch/grasp_tilt20_ablated030.launch`
- `R0/env/launch/grasp_tilt20_hollow030.launch`（true hollow，20°，`Table1AblatedOffset=0.30` + `Table1AblatedDeleteTargetPoly=true`）
- `R0/env/run_table1_scene.sh`
- `R0/env/run_table1_scene_ablated.sh`
- `R0/env/run_table1_scene_hollow030.sh`
- `R0/env/patches/apply_table1_ablated.py`（旧平移补丁）
- `R0/env/patches/apply_table1_hollow.py`（只删除目标多面体的补丁）
- `R0/env/patches/apply_table1_hollow_shift.py`（shift + delete 组合补丁）
- `R0/env/patches/table1_hollow030.diff`（原始 `se3_planner.cc` vs true hollow 副本的实际 diff）
- `R0/analysis/capture_planner_geometry.py`
- `R0/analysis/table1_utilization.py`

WSL 侧：

- 原始：`/root/am-planner`，原始 commit，未修改
- 旧消融副本：`/root/am-planner-ablated`，仅 `se3_planner.cc` 增加 `Table1AblatedOffset` 分支
- true hollow 副本：`/root/am-planner-hollow030`，`se3_planner.cc` 增加 `Table1AblatedOffset` + `Table1AblatedDeleteTargetPoly` 组合逻辑
- 场景：`/root/r0_scenes/tilt20.launch`、`tilt20_ablated030.launch`、`tilt20_hollow030.launch`

结果：

- proposed：`R0/results/table1/tilt20/`
- ablated 0.30：`R0/results/table1_ablated/tilt20_ablated030/`（历史分支）
- **true hollow 主口径**：`R0/results/table1_hollow030/tilt20_hollow030/`（含 `true_hollow_summary.json`、`eval_grasp.json`）
- 角度扫描：`R0/results/table1/tilt30/`、`tilt40/`
- 偏移扫描：`R0/results/table1_ablated/tilt20_ablated/`（0.20）、`tilt20_ablated035/`（0.35）

---

## 6. 结论

`TABLE_I_REPLICATION_STATUS = PARTIALLY_REPRODUCED_INDEPENDENT_EXPERIMENT_RECONSTRUCTION`

最可信的正面结果：**20° 倾斜面、作者原始 active generation、同一 `grasp` 配置下，final cost 3.14e3，EE–object 距离 0.040 m，active pair 覆盖 94.573% 的“斜面上方、footprint 内”自由空间**。这与论文 Proposed 的 3.54e3 / 0.027 m / 100% 同量级。

最需要保留的反证：**proposed 同一运行 `ret=-1004`，body rate 与 arm vel 均超限；true hollow ablated 虽然全 SFC 覆盖率降到 28.778%、目标点不在任何多面体内，但 cost 8.39e4 仍比论文 9.51e5 低约 11.3 倍，EE–object 距离 0.385 m 比论文 0.267 m 远，且连续时间 body rate 仍超 0.695%**。因此 `TABLE_I_REPLICATION_STATUS` 保持 `PARTIALLY_REPRODUCED_INDEPENDENT_EXPERIMENT_RECONSTRUCTION`，不能升级为 `PAPER_RESULT_REPRODUCED`。

旧的 0.30 m 单纯平移结果（active pair 28.778%、all-SFC 98.738%）只保留为历史对照；`R0-F31` 的“标准长条多面体重新覆盖目标”缺陷已由 true hollow 构造解除，但 Table I 的 cost/距离精确复现仍未闭合。


