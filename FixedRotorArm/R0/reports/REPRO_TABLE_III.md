# REPRO_TABLE_III — 碰撞体积近似状态与场景审计

- 记录时间：2026-11-27（UTC+8）
- **状态：`NOT_EXECUTED`**
- 本文件只记录论文场景规格、仓库可用资产和阻塞原因；**没有生成任何成功率或迭代时间数值**。

---

## 1. 论文 Table III

| Method | Narrow Gate | Tilted Hole | Random Cubes | Avg Iter Time |
|---|---:|---:|---:|---:|
| Fast-Racing | 37.5% | 33.3% | 70.0% | 33.85 ms |
| REMANI | 100.0% | 100.0% | 70.0% | 123.73 ms |
| Proposed | 100.0% | 100.0% | 80.0% | 45.85 ms |

场景规格：

- Narrow Gate：gap `0.60 → 0.25 m`，步长 `0.05 m`，8 组；初始/终点机械臂 extended，EE `z=-0.2 m`。
- Tilted Hole：墙 + 倾斜孔，`20°/40°/60°`，EE 初始 `z=-0.07/-0.13/-0.2 m`，9 组。
- Random Cubes：12 个立方体，10 组随机配置。
- 共 27 trials；成功 = 到达目标且全轨迹无碰撞。
- REMANI：4×0.08 m 机体球 + 1×0.025 m 末端球 + 15×0.025 m 臂球。
- 论文称所有方法保持相同约束权重/超参数。

---

## 2. 仓库审计结果

| 场景 | 仓库资产 | 是否匹配 | 结论 |
|---|---|---|---|
| Narrow Gate | `map/narrow.py` | 否 | 硬编码 `wall_height=2.0`、`wall_thickness=0.5`、`gap_height=0.30`；没有 0.60→0.25 参数接口 |
| Tilted Hole | 未找到 | 否 | 没有倾斜孔生成器 |
| Random Cubes | 未找到 | 否 | 没有 12 立方体生成器/随机种子 |
| 碰撞检测 | 未找到独立检查器 | 未知 | 不能只凭规划器发布轨迹判定成功 |
| 场景 launch | 无引用 | 否 | 全仓库 launch 未引用 `narrow.py`；它可能是旧场景/死脚本 |

因此 Table III 不能从作者仓库直接复现；若继续，只能做**独立场景重建 + 独立碰撞检测**，并标 `INDEPENDENT_EXPERIMENT_RECONSTRUCTION`。

---

## 3. 为什么本轮没有执行

- Table I 仍是 `PARTIALLY_REPRODUCED_INDEPENDENT_EXPERIMENT_RECONSTRUCTION`，没有闭合作者场景；
- Table III 需要先重建三种地图、固定随机种子、实现全轨迹碰撞检查，工作量大于单次 `grasp` 运行；
- 若直接拿 `narrow.py` 的 `gap=0.30` 当论文八档 gap 之一，会制造“只跑了一档就宣称 8 组”的假复现。

---

## 4. 下一步最小可执行方案

1. 独立实现 Narrow Gate：参数化 gap `0.60→0.25`，8 组；固定 start/end 与 EE `z=-0.2`。
2. 独立实现 Tilted Hole：三档角度 × 三档 EE 初始 z，9 组。
3. 独立实现 Random Cubes：12 个立方体、固定 seed、10 组；记录每个 seed。
4. 统一碰撞检查：对发布轨迹做全轨迹离散扫掠 + REMANI 球体近似，逐 trial 判“到达 + 无碰撞”。
5. 同一优化器预算下跑 Fast-Racing/REMANI/Proposed 三种几何，报告成功率与平均迭代时间；不得用规划器自身的安全惩罚代替碰撞检查。

在上述 1–4 完成前，`TABLE_III_REPLICATION_STATUS` 保持 `NOT_EXECUTED`。
