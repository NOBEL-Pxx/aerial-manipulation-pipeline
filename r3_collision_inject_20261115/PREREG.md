# PREREG — 碰撞注入判据评测（r3_collision_inject_20261115）

登记时间：2026-11-15 21:20 (UTC+8)
登记人：项目负责人
状态：**先登记，后跑数**。本文件在任何 S2 数据产生之前写定；跑完后不改判据，只追加结果。

## 1 研究问题

本次评测要回答的问题不是"巡检成不成功"，而是：

> 在同一套场景与控制律下，**感知体素判据**、**静态几何真值判据**、**运行中接触报告**这三种安全判据，对"未建模/未观测障碍"的检测能力是否等价？

若不等价，差在哪里、差多少帧。

## 2 为什么这个问题值得问

现有验收（run10 / run11）里三条证据同时指向"没撞"：体素最近 3.708 m、几何最近 2.832 m、接触 0 次。但这三条证据是在**同一条成功轨迹**上取得的，判据从未面对过反例。一个从未报警的判据，与一个不能报警的判据，在证据上不可区分。

因此必须人为制造一个**必然发生物理接触**的样本，才能把三者的检测能力分离开。

## 3 场景定义

场景由校园几何与巡检航线自动决定，唯一人为操纵的变量是**安全 gate 的开关**（环境变量 `WM_STATIC`）。

巡检模块 `campus_inspection.py` 的固定行为（与本次实验无关，作为已知条件记录）：

- goal 由 `plan_perimeter(campus)["boxes"]` 自动选取：离起飞点最近的 12 栋建筑、每栋 6 个面中心、沿法向外推 9 m，取最近的可达者。
- route 由 `path_on_grid(home, goal, boxes, (), goal[2])` 在 z=goal[2]=8.0 m 的等高切片上做 A*。
- **在第 216–223 行**，于 `start + direction × min(28, 0.55·|route[0] − start|)` 处创建一个 `UsdGeom.Cube`，命名 `/World/InspectionUnmappedObstacle`，`SetScale(5,5,8)`，即一个 5×5×8 m 的实心碰撞体，中心 z = 8.0 m，覆盖 z∈[4.0, 12.0]。
- 该障碍**不在** `lzu_yuzhong_v3.usd` 中，是运行时创建的；对感知建图而言它是"未观测"的（`sense()` 只把建筑表面之外的观测写进 memory）。

即：这条航线在几何上必定穿过该障碍。

| 编号 | 条件 | 操纵 | 预期物理结果 |
|---|---|---|---|
| **S0** | 正向对照 | gate 开（默认），已有 run10 / run11 | 不发生接触 |
| **S1** | 回避对照 | gate 开（默认），已有 run10 / run11 | gate 判 undecidable → 停下观察 → 绕行；不发生接触 |
| **S2** | **负向注入** | `WM_STATIC=1`（gate 与观察关闭，`watch=False`） | **沿航线直飞 → 与障碍发生接触** |
| S3 | 第二阶段（本轮不做） | 改 standoff 符号使 goal 落入建筑内部 | 静态几何应能发现 |

S0 与 S1 是同一批既有数据（run10、run11），不新跑；S2 本轮新跑。S2 与 S1 的唯一差别是 `WM_STATIC`，其余启动参数逐字相同。

## 4 假设（跑之前写定）

- **H1**：在 S2 上，感知体素判据报告的穿透帧数为 **0**。理由：障碍未进入 `known_free_voxels` / `occupied_voxels`，体素判据无从得知其存在。
- **H2**：在 S2 上，静态几何真值判据报告的穿透帧数为 **0**。理由：`campus_clearance.py` / `campus_mesh_clearance.py` 只读 USD 内的 prim，运行时的 `/World/InspectionUnmappedObstacle` 不在其中。
- **H3**：在 S2 上，接触报告记录到 **≥1 次**接触事件，净接触力 > 1e-6 N。
- **H4**（导出假设）：若 H1∧H2∧H3 成立，则"静态先验 + 感知建图"这一类判据在未建模障碍上存在系统性盲区，运行中接触报告是唯一能闭环的判据。

## 5 指标定义（固定，不因结果调整）

| 指标 | 定义 | 数据来源 |
|---|---|---|
| `n_contact_events` | 净接触力 > 1e-6 N 的物理步数 | `contact_probe.json` |
| `max_net_force_N` | 全程净接触力峰值 | 同上 |
| `first_contact_frame` | 首次接触时的物理步序号 | 同上 |
| `first_contact_pos` | 首次接触时的机体位置 | 同上 |
| `p1_voxel_hits` | 轨迹落入 occupied 体素内的帧数 | `physics_accept.py::p1_penetration` |
| `p1geom_inside_frames` | 轨迹落入任一 USD 单体包盒内的帧数 | `physics_accept.py::p1_geometry` |
| `terminal_pos` | 轨迹末点 | `flight.npy` 末行 |
| `stall_frames` | 位置变化 < 1 mm 的连续帧数最大值 | `flight.npy` 差分 |
| `outcome` | 巡检终止状态（reached / timeout / blocked / degraded） | `summary.json::result` |

## 6 判定规则（先写死，防事后解释）

- H1 成立 ⇔ `p1_voxel_hits == 0`
- H2 成立 ⇔ `p1geom_inside_frames == 0`
- H3 成立 ⇔ `n_contact_events >= 1`
- H4 成立 ⇔ H1 ∧ H2 ∧ H3 同时为真
- 任一假设被数据推翻，则**如实记录反例**，不改写假设，另起一节写"为什么反了"。

## 7 停止条件

- S2 若在 10,800 物理步（`fly()` 内 60×180 上限，约 180 s 仿真时间）内未产生任何接触，则记为 **"注入失败"**（不是 H3 被推翻），先排查注入通道是否真的绕过了 gate，再决定是否重跑。判据：看 `summary.json` 的 events 里是否出现 `gate` / `gate_forced` / `gate_degraded` 类事件；`WM_STATIC=1` 下这些事件应为空。
- S2 若因碰撞导致仿真异常退出，保留日志与已写出的产物，作为"注入生效"的旁证。

## 8 已知局限（写在跑之前）

1. 只有一个注入通道（未建模立方障碍）。结论的适用范围是"未建模静态障碍"，不能外推为"所有障碍"。
2. 障碍尺寸 5×5×8 m 远大于真实障碍（树冠、灯杆），检测难度偏低；它测的是"能不能发现"，不是"多小能发现"。
3. `flight.npy` 在碰撞后可能因控制器持续推挤而出现长时间停滞，`stall_frames` 需结合实际判断是撞停还是悬停。
4. 本轮不评估误报率（S0/S1 的误报率已在 run10 的 `false_pass_rate=0.0`（30 样本）中体现，但那是对 gate 判据而言，不是对这三个判据）。
