# REPRO_ABLATION — R0.4 Table I / Table III / Table II 状态

- 记录时间：2026-11-27（UTC+8）
- **总状态：`TABLE_I_PARTIALLY_REPRODUCED / TABLE_III_NOT_EXECUTED / TABLE_II_BLOCKED`**
- 重要变更：不再把 `write`/`pull` 默认无轨迹当作所有消融的统一阻塞条件；Table I 使用独立 `grasp` 倾斜面场景推进，`write`/`pull` 只保留版本化数值诊断分支。
- 本文件不含补造的论文数值；所有非作者参数都标 `INDEPENDENT_EXPERIMENT_RECONSTRUCTION`。

---

## 1. 为什么不再统一阻塞

R0.3 的事实是：

| 任务 | 原始运行 | 能否进入 Table I/III |
|---|---|---|
| `grasp` | 发布 4 段轨迹；body rate 1.5048 轻微超限 | 可作为 Table I 几何骨架 |
| `lift` | 发布 3 段轨迹；body speed 1.011 超限 | 不用于 Table I |
| `write` | 默认无轨迹；诊断有轨迹但约束越界 | 不用于 Table I/III |
| `pull` | 默认无轨迹；诊断有轨迹但约束越界 | 不用于 Table I/III |
| `strike` | 未跑；依赖 IL checkpoint | 不用于 Table II |

因此 R0.4 的正确顺序是：**先 Table I（只需 `grasp` 几何）→ 再 Table III（公开几何场景）→ Table II（等 IL checkpoint/data）**。`write`/`pull` 不再是 Table I 的前置条件。

---

## 2. Table I — Active Polyhedron Generation

### 2.1 状态

`TABLE_I_REPLICATION_STATUS = PARTIALLY_REPRODUCED_INDEPENDENT_EXPERIMENT_RECONSTRUCTION`

- 作者精确倾斜角、初始位置、目标坐标、SFC 参数、ablated 几何未在论文/仓库中给出；
- 仓库 `se3_planner.cc::SfcGenerate()` 只有 active generation，没有 `ablate` 开关；
- 因此 ablated 分支是本轮在独立副本上实现的“active 两多面体沿表面法向平移 + 删除非 active 且包含目标点的标准多面体”，不是作者原始实现；当前主口径为 `/root/am-planner-hollow030` 的 true hollow。

### 2.2 结果摘要

| 方法 | 本轮 cost | 本轮距离 (m) | 本轮全 SFC 利用率 | 论文 cost | 论文距离 | 论文利用率 |
|---|---:|---:|---:|---:|---:|---:|
| Proposed 20° | 3140.22 | 0.040385 | 94.573% | 3.54e3 | 0.027 | 100% |
| Ablated 20°/0.30 m + true hollow | 83910.8 | 0.385317 | 28.778% | 9.51e5 | 0.267 | 27.1% |

- Proposed：`phase1/phase2 ret=-1004`，`TRAJECTORY_PUBLISHED=true`，`OPTIMIZER_RETURN_OK=false`，`TRAJECTORY_FEASIBLE=false`（body rate +0.825%，arm +0.075%）。
- True hollow ablated：两阶段 `ret=1`，`TRAJECTORY_PUBLISHED=true`，`OPTIMIZER_RETURN_OK=true`，`TRAJECTORY_FEASIBLE=false`（连续时间 body rate +0.695%，arm 通过）。
- True hollow 的日志 `remaining_target_cover=0`，4 个最终多面体对目标点的半空间余量全部 `>0`；全 SFC 覆盖率 `28.778%`，实际 active pair `[0,1]` 的 footprint 口径为 `21.514%`。
- 旧 0.30 m 单纯平移分支（active pair 28.778%、all-SFC 98.738%）保留为历史对照，不再作为主口径。

### 2.3 结论

可以支持“方向性趋势”：proposed 的 cost 明显低于 ablated，true hollow 的全 SFC 利用率 `28.778%` 与论文 `27.1%` 相差仅 `+1.678 pp`；不能支持“Table I 精确复现”，因为 true hollow 仍是独立几何，cost 比论文低约 11.3 倍、距离比论文远 `0.118 m`，proposed 求解器仍未正常返回。详见 `REPRO_TABLE_I.md`。

---

## 3. Table III — 碰撞体积近似

`TABLE_III_REPLICATION_STATUS = NOT_EXECUTED`

论文要求：

| Method | Narrow Gate | Tilted Hole | Random Cubes | Avg Iter Time |
|---|---:|---:|---:|---:|
| Fast-Racing | 37.5% | 33.3% | 70.0% | 33.85 ms |
| REMANI | 100.0% | 100.0% | 70.0% | 123.73 ms |
| Proposed | 100.0% | 100.0% | 80.0% | 45.85 ms |

场景规格：

- Narrow Gate：gap `0.60 → 0.25 m`，步长 `0.05 m`，8 组；EE `z=-0.2 m`。
- Tilted Hole：`20°/40°/60°`，EE `z=-0.07/-0.13/-0.2 m`，9 组。
- Random Cubes：12 个立方体，10 组随机配置。
- 共 27 trials；成功 = 到达目标且全轨迹无碰撞。
- REMANI 几何：机体 4×0.08 m 球；末端 1×0.025 m 球；上下臂 15×0.025 m 球。

当前事实：

- `map/narrow.py` 存在，但它是独立脚本，硬编码 `wall_height=2.0`、`wall_thickness=0.5`、`gap_height=0.30`，且全仓库 launch 没有引用它；与论文 Narrow Gate 的 `0.60→0.25 m` 八档 gap、Tilted Hole 的 `20/40/60°`、Random Cubes 的 12 个立方体都不对应。
- 未找到 Random Cubes 生成器与随机种子；未找到 Tilted Hole 生成器。
- 未运行任何 Table III trial；
- 不能只凭优化器发布轨迹算成功，必须独立做碰撞检查。

因此 Table III 仍是 `NOT_EXECUTED`，不是“失败”，也不是“部分成功”；仓库中的 `narrow.py` 只能视为不匹配的旧场景脚本。

---

## 4. Table II — IL 消融

`TABLE_II_IL_STATUS = BLOCKED_NO_CHECKPOINT_DATA_STRIKE_CONFIG`

- 无 `Polynomial-DiT` checkpoint、训练数据、作者 `strike` 配置；
- `MultiLayerOpt=False` 不等于关闭 IL，不能把 `write/pull` 的该配置当作 IL 消融；
- 论文 Table II 的 HTML 表头残缺，正式 PDF 列定义尚未闭合（`R0-F23`）；
- 已记录论文公开的部分 roll 条件数值，但未执行任何 IL trial。

---

## 5. 公平性检查清单

- [x] 固定 commit `7ea9a0a...` + `R0-COMPAT-01`；消融只改独立副本
- [x] Table I 固定 `grasp.yaml`、`TotalT`、`QdIntervals`、惩罚权重、`overlap=5`
- [x] 记录每个场景的 launch、轨迹、日志、地图与结果目录
- [x] 记录求解器返回码；不把“发布轨迹”当“收敛”
- [x] 不把 20°/0.30 m 写成作者参数
- [x] 不补造论文未报告的逐任务数值
- [ ] Table III 地图/种子/碰撞检测尚未核对
- [ ] Table II checkpoint/data 未获取

---

## 6. 结论

R0.4 当前交付的是一个**可审计的 Table I 独立重建**，不是完整论文复现：

1. Proposed 20° 的 cost/距离/利用率与论文同量级，但 `ret=-1004` 且连续时间约束超限；
2. True hollow ablated（0.30 m 平移 + 删除目标多面体）的全 SFC 利用率为 28.778%，与论文 27.1% 相差 `+1.678 pp`，目标点不在任何最终多面体内；但 cost `8.39e4` 比论文 `9.51e5` 低约 11.3 倍、距离 `0.385 m` 比论文 `0.267 m` 远，连续时间 body rate 仍超 0.695%；
3. Table III 未执行；Table II 缺 checkpoint/data；
4. `R0-F31` 的“标准长条多面体重新覆盖目标”缺陷已由 true hollow 解除；下一步若继续 Table I，只剩精确场景/cost 与距离差异，或转向 Table III 的公开几何实验。

