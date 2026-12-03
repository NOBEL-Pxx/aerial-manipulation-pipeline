# R2.3 AM-Planner 收口报告

日期：2026-11-28  
状态：**AM_PLANNER_PLANNING_BASELINE_ARCHIVED / 本轮未重新运行**  
归档含义：只归档既往规划结果与接口边界，不等于论文场景已复现。

## 1. 保留的既往工作

以下工作不因 R2 切换而丢弃：

- Ubuntu 20.04 / ROS Noetic 环境；
- 作者原始代码构建；
- grasp/lift 轨迹发布；
- write/pull 终止机制诊断；
- Table I 独立重建；
- 连续时间约束审计。

这些都是“已做过的审计与部分运行”，不是“论文实验已复现”。R2 阶段一没有重新构建、重新运行或重新核对 AM-Planner，因此本报告不新增任何数值结论。

## 2. R2 只保留三个任务

### 任务一：Table I 正式收口

核对：

- 作者 Figure 8 的消融定义；
- waypoint distance 指标口径；
- 同场景 SFC 覆盖率；
- 轨迹连续时间约束。

若作者原始实验几何无法获得，输出**独立重建结论**，然后结束数值拟合。**不再调 20° 倾角、0.30 m 偏移或目标排除多面体去追论文 cost。**

### 任务二：原始运行质量审计

在已有 grasp/lift 轨迹上，把状态拆成四个独立判定：

| 判定 | 含义 |
|---|---|
| `TRAJECTORY_PUBLISHED` | 轨迹消息真的发布 |
| `OPTIMIZER_RETURN_OK` | 优化器返回正常 |
| `TRAJECTORY_KINEMATICALLY_FEASIBLE` | 轨迹满足运动学约束 |
| `COLLISION_CHECK_PASS` | 独立碰撞检查通过 |

没有验证的项保持 `UNVERIFIED`，不得用“轨迹能发布”替代“碰撞通过”。

### 任务三：保留全身规划器接口

目标是形成独立接口，而不是马上移植 FRA：

```
task definition
      ↓
AM-Planner
      ↓
body trajectory + delta end-effector trajectory
      ↓
reference validation
      ↓
execution interface
```

现阶段只验证：

- 轨迹格式；
- 时间同步；
- 参考坐标系；
- 末端 delta 与机体轨迹的拼接关系。

**不验证/不声称**：

- 不把 delta 末端位置轨迹当作关节力矩；
- 不当作关节角轨迹；
- 不立即移植到 FRA 三关节臂；
- 不用 AM-Planner 的规划成功替代接触控制成功。

## 3. 停止条件

满足以下两条即可结束 AM-Planner 收口：

1. 一个可信的原始规划案例（轨迹发布 + 优化器返回 + 运动学/碰撞检查至少可独立说明）；
2. 一份明确的 Table I 独立重建结论（含“可比/不可比”判定）。

若 Table II/III 缺乏必要资产，保留 `NOT_REPRODUCED`，**不再因此阻塞 PAC / CA-NMPC 接触主线**。

## 4. 当前判定

| 项 | 状态 |
|---|---|
| 源码 commit 重新冻结 | **未做** |
| 本轮原始运行 | **未做** |
| Table I 正式收口 | **未完成** |
| 四状态运行质量审计 | **未完成** |
| 规划接口 | **未形成** |
| 是否可作为接触基线 | **否**，AM-Planner 是规划器，不是接触控制器 |
| 是否可迁移 FRA | **未授权**，接口未验证 |

## 5. 与 R2 其他线的关系

- AM-Planner 只占 20% 资源，优先级低于 PAC 与 CA-NMPC。
- 它解决的是“全身规划 + 末端参考生成”，不解决“接触力如何产生/保持”。
- 因此即使 AM-Planner 收口完成，也不能替代 PAC 或 CA-NMPC 的接触实验。
- 反之，PAC/CA-NMPC 的接触成功，也不能证明 AM-Planner 的规划器在 FRA 上可行。

## 6. 下一步

1. 重新冻结 AM-Planner 的 commit、子模块、构建方式和依赖版本。
2. 用已有 grasp/lift 日志逐项填四状态，缺证据的写 `UNVERIFIED`。
3. 写 Table I 独立重建结论文档，不再做无边界参数搜索。
4. 形成只读接口和格式检查脚本；不接 FRA 执行器。
5. 完成后回填本报告，标注真实数值与证据路径。

## 7. Stage 2 归档判定（2026-11-28）

本阶段没有重新运行 AM-Planner。基于既有记录，只做低成本归档：

| 项 | 判定 |
|---|---|
| `AM_PLANNER_PLANNING_BASELINE_ARCHIVED` | **是**，仅归档既有 grasp/lift 结果与接口说明 |
| `FOUR_STATE_RUN_AUDIT` | **UNVERIFIED**（未逐项核对轨迹发布/优化器返回/运动学/碰撞） |
| `TABLE_I` | **INDEPENDENT_RECONSTRUCTION_ONLY**，不是作者精确复现 |
| `PAPER_SCENE_REPRODUCED` | **NOT_REPRODUCED** |
| `BODY_TRAJECTORY + DELTA_EE_TRAJECTORY` 接口 | 文档已定义格式/坐标系/时间同步要求，**未形成可执行接口** |
| 是否阻塞 CA-NMPC | **否** |

保留 `NOT_REPRODUCED` 的场景，不因 AM-Planner 阻塞 CA-NMPC 接触主线。若后续要升级为“作者场景复现”，必须补四状态审计与 Table I 证据，不能仅凭本文档宣称。
