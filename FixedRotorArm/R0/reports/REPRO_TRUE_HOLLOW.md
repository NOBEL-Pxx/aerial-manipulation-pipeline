# REPRO_TRUE_HOLLOW — Table I ablated 的真实目标排除构造

- 记录时间：2026-11-27（UTC+8）
- 论文：`Whole-Body Integrated Motion Planning for Aerial Manipulators`，IEEE T-RO 2025，DOI `10.1109/TRO.2025.3626619`
- 代码基线：`SYSU-HILAB/am-planner`，commit `7ea9a0a4c5a338efee1bf97c7f7e3e638e7d0d5d`
- 状态：`TRUE_TARGET_EXCLUSION_HOLLOW / TABLE_I_STILL_PARTIALLY_REPRODUCED`
- 性质：`INDEPENDENT_EXPERIMENT_RECONSTRUCTION`，不是作者 Figure 8(b) 的原始实现

---

## 1. 要解决的问题

旧 ablated 分支只把 active 两多面体沿倾斜面法向平移 `0.30 m`。这会让 active pair 留下一个空腔，但主循环仍生成一个包含目标点的标准长条多面体；该多面体重新盖住空腔，导致：

- active pair 的 footprint 覆盖率 `28.778%`；
- 全 SFC 覆盖率仍为 `98.738%`；
- 目标点仍在某个最终多面体内。

因此旧结果不能与论文 Table I 的 Ablated `27.1%` 直接比较。需要的是“目标点不被任何最终 SFC 多面体覆盖”，而不是“把两个多面体挪开、让标准走廊继续盖住目标”。

---

## 2. 构造

在独立副本 `/root/am-planner-hollow030` 上同时启用两个补丁，原始仓库 `/root/am-planner` 不变：

1. `Table1AblatedOffset=0.30`
   - active 两多面体沿局部表面法向平移 0.30 m。
2. `Table1AblatedDeleteTargetPoly=true`
   - 在 `SfcGenerate()` 完成所有 `decompPolys` 生成并追加 `z<=MapHeight`、`z>=0.5` 两个半平面之后；
   - 收集所有 `inter_info[i](0)==2.0` 的目标点；
   - 遍历每个多面体：如果索引在 `inter_polys_ids` 中则保留；如果非 active 且 `poly.inside(target)` 则删除；其余保留；
   - 对保留但仍包含目标的多面体追加 `z >= target_z + 0.05` 半平面兜底；
   - 重映射 `inter_polys_ids` 的旧索引，重建 `decompPolys` 与 `ellips`。

没有修改任务参数、目标函数、LBFGS 迭代预算、`grasp.yaml` 或 `overlap=5`。补丁不引入新的控制算法。

核心代码文件：

- Windows：`R0/env/patches/apply_table1_hollow_shift.py`
- diff：`R0/env/patches/table1_hollow030.diff`
- WSL：`/root/apply_table1_hollow_shift.py`
- 源码：`/root/am-planner-hollow030/src/plan/traj_opt/src/se3_planner.cc`
- 编译库：`/root/am-planner-hollow030/devel/.private/traj_opt/lib/libse3_planner.so`

---

## 3. 运行

场景：20° 倾斜台面，目标 `[0,0,0.6]`，start `[-3,0,1.2]`，end `[3,0,1.2]`，`grasp` 任务。

```bash
bash /root/run_table1_scene_hollow030.sh tilt20_hollow030 240
```

关键日志：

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

说明：

- 日志 `polyhedron 1 and 2` 是 1-based 打印；捕获 JSON 中 active 索引为 `0,1`。
- 只删除 1 个非 active 目标多面体，最终剩 4 个多面体。
- `remaining_target_cover=0`。
- 4 个最终多面体对目标点的最大半空间余量：`1.034554`、`0.308169`、`0.246941`、`0.348675`，全部 `>0`，目标点不在任何多面体内。

---

## 4. 结果

### 4.1 轨迹

| Metric | Value |
|---|---:|
| final cost | `83910.8` |
| 段数 / 总时长 | 4 / `6.038515 s` |
| 最近 EE–object | `0.385317 m @ 2.809516 s` |
| body max vel | `2.429158 m/s`（上限 5，通过） |
| body max rate（离散） | `1.510110 rad/s`（超 0.674%） |
| body max rate（连续 20k/段） | `1.510426 rad/s`（超 0.695%） |
| arm max vel | `0.114654 m/s`（上限 0.15，通过） |
| thrust | `8.446010–12.177617 m/s²`（通过 `[3,15]`） |
| 两阶段返回 | `ret=1` / `ret=1` |
| EE 到台面点云最小间隙 | `0.384498 m @ 2.9359 s`（EE 单点，不是全机体碰撞） |

三态：

```text
TRAJECTORY_PUBLISHED = true
OPTIMIZER_RETURN_OK = true
TRAJECTORY_FEASIBLE = false  # 连续时间 body_rate_ok=false
```

### 4.2 SFC 覆盖率

同一 0.5 m 球、同一拟合台面、`table1_utilization.py` 显式 active ids `0,1`：

| 口径 | 覆盖率 |
|---|---:|
| 球内全部 free space | 23.461% |
| 球内 free 且 `z>=0.5` | 28.952% |
| 球内 free 且在斜面上方 | 29.614% |
| 球内 free、斜面上方、台面 footprint 内（**全 SFC**） | **28.778%** |
| 实际 active pair `[0,1]`，同上 footprint 口径 | 21.514% |
| 目标点是否在任何多面体内 | **否** |

全 SFC `28.778%` 与论文 Ablated `27.1%` 相差 `+1.678 pp`。这是整张 SFC 第一次接近论文值，而不是仅 active pair 的局部口径。

边界说明：本轮删除的是“覆盖目标”的 1 个非 active 多面体；仍保留了 2 个不覆盖目标的非 active 多面体，它们对 footprint 口径贡献约 `7.264 pp`。若把 hollow 定义为“只保留 active pair”，全 SFC 会降到 `21.514%`，但那是更严格的另一个构造，尚未重跑优化器。

---

## 5. 解释边界

可以说的：

- 目标点确实不在任何最终 SFC 多面体内；
- 全 SFC 覆盖率从旧分支 `98.738%` 降到 `28.778%`；
- `28.778%` 与论文 `27.1%` 只差 `1.678 pp`；
- 两阶段 LBFGS 均返回 `1`，arm 速度通过。

不能说的：

- 不能称 `PAPER_TABLE_I_ABLATED_REPRODUCED`：本构造仍是独立重建，20° 与 0.30 m 不是作者确认参数；
- 不能称“cost 已复现”：`83910.8` 比论文 `9.51e5` 低约 11.3 倍；
- 不能称“距离已复现”：`0.385317 m` 比论文 `0.267 m` 远 `0.118 m`；
- 不能称“轨迹可行”：连续时间 body rate `1.510426 rad/s` 仍超 `1.5` 上限 `0.695%`；
- 不能把 `28.778%` 直接写成 `27.1%`。

结论：`R0-F31` 的“标准长条多面体重新覆盖目标”缺陷已解除；Table I 的 cost/距离精确复现仍未闭合，整体状态保持 `PARTIALLY_REPRODUCED_INDEPENDENT_EXPERIMENT_RECONSTRUCTION`。

---

## 6. 证据文件

- 结果目录：`R0/results/table1_hollow030/tilt20_hollow030/`
- 日志：`launch.log`
- SFC：`polyhedra.json`
- 轨迹：`trajectory.yaml`、`trajectory_arm.yaml`
- 离散评估：`eval_grasp.json`、`grasp_metrics.json`、`grasp_timeseries.csv`
- 机器摘要：`true_hollow_summary.json`
- 连续审计：`R0/reports/continuous_time_audit/continuous_time_audit.json` 中 `case=table1/truehollow030_tilt20`
- 报告：`R0/reports/REPRO_TABLE_I.md` 第 2.5 节
- 台账：`R0/reports/REPRO_FAILURE_LEDGER.md` `R0-F31`
