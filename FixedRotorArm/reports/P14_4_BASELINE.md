# P14.4 成熟基线核查（预算内，不运行）

P14.2 已经给出不能排除任务的严格必要条件，因此按用户的停止规则不再启动新的小规模扫描。本节只核查公开实现，不把 `D_hybrid` 冒充强基线。

| 基线 | 公开 | 与本冻结模型的匹配 | 本轮是否复现 |
|---|---|---|---|
| OCS2 mobile-manipulator MPC | 是 | 6-DOF 臂 + 2D/3D 基座，公开例子是运动学速度控制，不含旋翼一阶滞后和单侧墙接触 | 否 |
| Crocoddyl multi-contact OC | 是 | 浮基多接触 DDP/FDDP，接触序列与摩擦锥需为本任务重写 | 否 |
| MuJoCo whole-body iLQR MPC | 是 | 引擎最接近，但公开基线是腿足短时域，不是 4.2 s 硬约束接触/撤离任务 | 否 |

结论：`NOT_RUN_BUDGET_STOP`，`simulation_evaluations=0`，`new_controllers=0`。没有成熟基线被复现，因此不能声称成熟基线也找不到见证；P13 的有限候选回放仍是唯一的 `NO_WITNESS_FOUND` 证据，且其范围有限。
