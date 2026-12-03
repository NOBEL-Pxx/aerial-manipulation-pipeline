# acceptance — 碰撞注入判据评测

登记时间：2026-11-15 21:23 (UTC+8)

## 1 通过条件（全部满足才算本轮有效）

| # | 条件 | 检验方式 |
|---|---|---|
| A1 | S2 的 gate 确实被关闭 | `collision_S2_static/summary.json` 的 `events` 中不含 `kind in ("gate","gate_forced","gate_degraded")`；`gate_counts` 为空或 {} |
| A2 | S2 确实沿原航线直飞，未被重规划绕开 | `flight.npy` 前 60 帧方向与 `original_route[0]` 方向夹角 < 15°；且轨迹与 barrier 中心的最小距离 < barrier 半径对角线 |
| A3 | S2 产生接触（注入生效） | `contact_probe.json::n_contact_events >= 1` |
| A4 | 三判据在同一份轨迹上给出判决 | `physics_accept.json` 的 `P1_penetration.hits` 与 `P1_geometry.single_boxes.inside_frames` 均对该 `flight.npy` 计算 |
| A5 | 既有正向数据未被污染 | `isaac_accept_run10`、`isaac_accept_run11` 的 sha256 与本轮开始前一致 |

A1、A3 任一失败 → 本轮记为"注入失败"，结论不可用，需先修注入通道。
A1 通过但 A3 失败 → 记为"注入生效但未接触"（说明飞行器在接触前被其它机制拦下），需查原因后再判 H3。

## 2 判据有效性条件

| # | 条件 | 含义 |
|---|---|---|
| B1 | 体素判据与几何判据在 S2 上均未报警（H1∧H2） | 支持 H4：静态/感知类判据存在盲区 |
| B2 | 接触判据在 S2 上报警（H3） | 支持 H4：运行中接触是唯一闭环者 |
| B3 | H1 或 H2 任一被推翻（即某静态判据真的发现了障碍） | **反驳 H4 的关键结果**，必须原样报告，不得解释掉 |

## 3 交付物清单

必交：

- `PREREG.md`、`SPLIT_SPEC.md`、`acceptance.md`、`data_sha.json`（四件套）
- `collision_S2_static/{summary.json, flight.npy, contact_probe.json, physics_accept.json, campus_clearance.json, campus_mesh_clearance.json}`
- S2 双窗验收图（Isaac + Unity 同屏）
- 三判据对比表（S0/S1/S2 三行 × 三判据列）

## 4 不通过的自我声明

若最终结果与 H1–H4 不符，允许提交，但必须：

1. 在结果表里保留原假设；
2. 增设一节"结果与预注册不符之处"；
3. 不删改 PREREG 中的任何一行。

## 5 附：为什么把"注入是否生效"单列为 A1/A3

因为本轮最可能的失败模式**不是判据算错，而是注入没撞上**——飞行器可能被地形、被 gate 残留逻辑、被控制器限速拦在障碍前 0.45 m 处就判"reached"。这类失败会在数据上伪装成"判据正确报警"或"完全没有接触"，必须先用 A1/A3 把这层筛掉，再看 B1–B3。
