# P9.7 文献对照与科学创新门控

**阶段状态：完成；结论为“不进入新算法贡献候选”；`certified=false`。**

## 1. 文献对照

本轮检索聚焦三类与 P9 直接冲突的工作：飞行机械臂的时间最优/动态可行规划、全身耦合规划、以及欠驱动平台的接触力控制。以下均为公开论文页面，不把预印本当作已同行评审事实。

| 工作 | 关键内容 | 对 P9 的含义 |
|---|---|---|
| Guo et al., *Flying Calligrapher: Contact-Aware Motion and Force Planning and Control for Aerial Manipulation*, arXiv 2407.05587；RA-L，ICRA 2025 | 接触感知轨迹规划 + 混合运动—力控制；同时跟踪法向时变力和切向轨迹；实验报告位置/力 RMSE | “接触感知规划 + 力控制”已是成熟组合，P9.5 的 admittance 基线不是新方法 |
| Deng et al., *Whole-Body Integrated Motion Planning for Aerial Manipulators*, arXiv 2501.06493，2025 | 四旋翼 + 机械臂全身耦合轨迹优化；同时约束碰撞、动态可行性与运动学可行性；仿真与实机 | “自由基座 + 机械臂联合规划”已有全身优化框架；P9.4 的 12 参数开环搜索只是弱基线 |
| Liu, Keviczky, Sun, *Contact-Aware Incremental Model Predictive Control for an Underactuated Aerial Manipulator*, arXiv 2609.11661，2026 | 欠驱动四旋翼 + 单连杆机械臂；NMPC 做末端位置/法向力跟踪，全身 INDI 抗摩擦/气动扰动；仿真与实机，覆盖垂直/倾斜表面、多种参考力、摩擦与风 | 与本项目最接近的强基线：欠驱动平台上的接触力跟踪已被 NMPC+INDI 做到实机；P9.5 的原型正例不能作为新算法证据 |
| Luo et al., *Time-Optimal Handover Trajectory Planning for Aerial Manipulators based on Discrete Mechanics and Complementarity Constraints*, arXiv 2209.00533，2022 | 离散力学 + 互补约束的时间最优轨迹优化；把任务机会与飞行动力学一起优化 | 时间最优/时间分配不是空白；简单全局降速更不是创新 |
| Welde, Paulos, Kumar, *Dynamically Feasible Task Space Planning for Underactuated Aerial Manipulators*, RA-L 2021 | 面向欠驱动飞行机械臂的任务空间动态可行规划 | 动态可行性检查与任务空间规划已有系统方法；P9.2 检查器是验证工具，不是新规划器 |
| Bodie et al., *Active Interaction Force Control for Contact-Based Inspection with a Fully Actuated Aerial Vehicle*, arXiv 2003.09516，2020/2021 | 全驱动/全向平台的变轴阻抗 + 直接力控制；接触检查实验 | 接触力控制早有成熟平台级实现；P9.5 的 5–30 N 原型阈值不构成方法新颖性 |
| Tzoumanikas et al., *Aerial Manipulation Using Hybrid Force and Position NMPC Applied to Aerial Writing* | 混合力/位置 NMPC，用于飞行书写 | 力/位置联合 NMPC 已是既有路线，P9.5 的 admittance 只是其简化基线 |

这些工作覆盖了 P9 原本可能声称的三个方向：时间重参数化、全身耦合规划、接触力控制。P9 目前的实现没有任何一个方向超出既有工作。

## 2. 科学创新门控

P9.7 要求只有在以下事实全部得到验证后，才把新方法列入正式论文贡献候选。

| 门控问题 | P9 证据 | 判定 |
|---|---|---|
| 固定任务与截止时间下是否存在非平凡的规划/控制缺口 | Task R 原参考无见证；但 B 0.25× 在放宽到 12 s 后任务成功，且仍有 11 步分配违约；不能证明缺口是非平凡的 | **未通过** |
| 成熟时间参数化、耦合控制或接触控制基线是否未充分解决 | 简单全局降速已在任务层成功；2026 NMPC+INDI 已在欠驱动平台实机做接触力跟踪；没有证据表明这些基线在本任务上必然失败 | **未通过** |
| 新方法在相同物理约束和计算预算下是否有可重复收益 | 没有新方法；12 参数搜索 72 次评价仍无 Task R 见证；接触正例仅 nominal/soft 6/9，stiff 0/3 | **未通过** |
| 是否有清楚算法新颖性或可证明性质，而非调参/降速 | 当前只有开环 Fourier/trim/基座偏移参数和 admittance 参数，没有新算法、没有稳定性/可行性证明 | **未通过** |

## 3. 创新性判断

**结论：P9 不支持任何“时间重参数化是新算法创新”的声明，也不支持把 admittance 接触正例包装成新控制方法。**

可以保留的贡献只限于：

- 一个统一、可复现的 MuJoCo 动态可行性检查器，能在同一任务定义下报告最坏时刻和剩余裕量；
- 一组明确的阴性/边界结果：Task R 原参考无见证，简单降速只在放宽时间且仍有分配违约时任务成功，接触正例对刚度敏感；
- 对 P8 “0.5 Hz 慢速成功”的语义修正：它是改变任务（1.5 周期）的演示，不是 Task R 见证。

这些属于**验证、基准和负结果**，不是新算法贡献。若后续要进入论文贡献候选，必须先补：同任务同截止时间的有效见证、与 2025/2026 强基线的同预算对照、跨刚度和跨平台的重复收益，以及可证明的算法性质。

## 4. 引用与边界

- 文献页面：`https://arxiv.org/abs/2407.05587`、`https://arxiv.org/abs/2501.06493`、`https://arxiv.org/abs/2609.11661`、`https://arxiv.org/abs/2209.00533`、`https://arxiv.org/abs/2003.09516`；
- Welde 预印本：`http://jakewelde.com/wp-content/uploads/2021/01/RAL_2021_Preprint.pdf`；
- Tzoumanikas 预印本：`https://escholarship.org/content/qt5bs7r7v7/qt5bs7r7v7.pdf`；
- 上述工作平台、执行器、接触模型与 FRA 原型不同，不能直接做数值优劣比较；本报告只用它们判断“方法新颖性”，不做跨平台性能声明。
