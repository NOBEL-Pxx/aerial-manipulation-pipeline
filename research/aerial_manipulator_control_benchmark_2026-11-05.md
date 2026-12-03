# 机载机械臂悬停补偿与强鲁棒控制技术对标

日期：2026-11-05  
对象：当前四旋翼 + SO-101 五自由度机械臂 Isaac Sim 系统  
基线：`visual_attachment_v1`

## 1. 结论先行

需要为飞行器设计专门的机械臂动作补偿层。当前固定增益位置/姿态控制器只能在慢速、准静态情况下工作；机械臂运动会同时改变整机质心、惯量、线动量和角动量，还会产生执行器时延、载荷变化与接触扰动。仅提高 PID 增益不能系统性消除这些耦合，反而可能放大噪声、饱和与相位滞后。

当前代码已经每帧计算系统质心，并加入 `r_com × thrust` 静态偏心力矩前馈。这是正确方向，但仍缺少：

1. 机械臂关节速度/加速度引起的动态反作用力与力矩；
2. 随构型变化的惯量矩阵及其导数；
3. 未建模耦合、气动和载荷变化的在线扰动估计；
4. 大幅位置设定值跳变的轨迹整形；
5. 面向电机饱和和机械臂约束的整机预测控制。

建议采用分层路线，而不是直接把整个系统换成一个黑箱“智能控制器”：

- 名义层：平滑参考轨迹 + SE(3) geometric control；
- 模型前馈层：基于机械臂状态的 time-varying centroidal wrench compensation；
- 鲁棒残差层：姿态环 INDI，位置环 L1 adaptive augmentation；
- 高级协调层：物理接触稳定后再上 end-effector-centric whole-body MPC。

## 2. 当前晃动的两类来源

### 2.1 前期大幅晃动：主要是参考量阶跃

现有流程会把无人机参考高度从约 1.55 m 一次切换到约 0.37 m，同时改变水平参考位置。控制器随后将期望速度、倾角和总推力直接限幅。这种 reference step 会主动制造大瞬态，即使机械臂完全不动也会晃动。因此，前期晃动不能全部归因于机械臂质心变化。

最低成本修正是把位置和关节命令统一改成 jerk-limited S-curve，显式限制速度、加速度和 jerk，并记录控制饱和时间。

### 2.2 机械臂运动期间晃动：静态 CoM 前馈不够

当前控制器实时计算总质心位置，并用质心到机体根节点的偏移补偿旋翼总推力产生的偏心力矩。这只能处理构型在某一时刻“停住”时的静态问题。机械臂运动时还存在：

- `m * r̈_com(q, q̇, q̈)` 线性反作用；
- `dH/dt` 角动量反作用；
- `I(q)`、`İ(q, q̇)` 带来的时变惯量项；
- 关节伺服滞后、摩擦、间隙和载荷未知量。

因此，完整补偿应该是六维 coupling wrench，而不是单独的质心位置修正。

## 3. 高飞团队及微分智飞对标

浙江大学 FAST Lab 官方页面将高飞列为实验室负责人，并注明其为 Differential Robotics（微分智飞）创始人兼 CEO；微分智飞官网则公开了自主导航、端到端感知控制和飞行机器人产品方向。公司网页属于产品信息，不能替代论文证据；控制方案应以团队公开论文为准。

### 3.1 HI-ARM：最接近本项目的架构

高飞团队 2026 年的 HI-ARM 实物系统采用 multi-level adaptive control：

- 在线更新 COG、惯量和随形变变化的控制分配矩阵；
- geometric tracking controller 作为名义控制；
- 位置环使用 L1 adaptive control 估计并补偿外力；
- 姿态环使用 INDI，根据电机/IMU反馈补偿外力矩；
- 抓取执行器另有角度与力矩反馈。

这与本项目的关键问题高度一致：不是让 PID 独自承担所有耦合，而是把已知的构型变化放入模型前馈，把未知残差交给快速扰动估计器。

### 3.2 Flying Hand：更高级但不适合作为第一步

团队的 Flying Hand 使用 fully-actuated hexarotor、四自由度机械臂、end-effector-centric whole-body MPC 和 L1 adaptation。论文的轨迹跟踪实验中，完整方法的 RMSE 优于去掉 L1 或去掉 MPC 的消融基线。这证明整机预测控制是长期正确方向，但其平台是六维独立力/力矩控制的 fully-actuated UAV；当前项目是欠驱动四旋翼，且真实接触动力学尚未冻结，直接照搬会同时改变模型、控制器和任务定义，难以定位误差来源。

### 3.3 “微分智飞算法”不是一个单一算法

公开证据显示，团队采用的是组合架构：trajectory optimization / MPC、geometric control、L1 adaptation、INDI、在线参数辨识和力觉反馈。将其概括为某个神秘的“智能飞”算法并不准确。对本项目最值得复用的是其分层思想和消融顺序。

## 4. 广泛文献证据矩阵

| 路线 | 代表证据 | 解决问题 | 证据与局限 | 对当前项目适配度 |
|---|---|---|---|---|
| 在线 CoG 估计 + geometric control | Fresk et al., 2017 | 时变质心导致的稳态偏差 | 实机机械臂扫动验证；对快速惯量变化覆盖有限 | 高，适合校准与慢动作 |
| 变量惯量耦合模型 + 前馈 | Zhang et al., 2024；Li et al., 2025 | 快速机械臂动作引起的力/力矩耦合 | 实机/仿真显示误差下降；依赖质量和连杆参数 | 很高，直接命中当前缺口 |
| L1 + geometric control | Wu et al., 2022/2025 | 非结构化、时变模型误差和外扰 | 实机平均跟踪误差约缩小 5 倍；滤波带宽与延迟必须谨慎 | 高，适合作为残差层 |
| INDI | Smeur et al., 2018；Tal et al., 2020 | 外力矩、气动扰动、模型不准 | 实机抗风/高速轨迹；依赖高频、同步、低噪声角加速度/执行器反馈 | 高，优先用于姿态环 |
| Adaptive INDI for UAM | Alothman et al., 2024 | 机械臂/未知载荷导致的惯量变化 | 针对 UAM 调整控制有效矩阵；通用性仍需本机验证 | 高，第二阶段可采用 |
| DOB / observer-based nonlinear control | 2024 TASE dual-arm study | 未知 CoM 和机械臂反作用 | 有稳定性分析和对比实验；观测器带宽与噪声折中 | 高，可作为 INDI/L1 备选 |
| ADRC + backstepping + dynamics compensation | Shi et al., 2021 | 耦合扰动和未建模动态 | 模型和控制完整；平台是 fully-actuated 八旋翼，迁移成本较高 | 中 |
| Whole-body MPC + L1 | Flying Hand, RSS 2025 | 端执行器精确跟踪、约束、整机协调 | 实机消融充分；原平台 fully-actuated，求解与建模成本高 | 中长期最高 |
| Coupled MPC + DOB | Lee et al., 2020 | 接触任务、约束与碰撞 | 实机开门；依赖任务动力学和接触模型 | 等真实接触稳定后再用 |

## 5. 建议的控制架构

```text
task / grasp planner
        |
jerk-limited UAV + arm references
        |
time-varying multibody model <--- q, q_dot, q_ddot, payload estimate
        |                         |
nominal SE(3) controller         +--> coupling wrench feedforward
        |                                  |
        +--------------- wrench sum <------+ 
                            |
                  L1 force residual + INDI torque residual
                            |
             CoM-aware motor control allocation + saturation guard
                            |
                         rotors
```

核心控制量应写成：

`w_cmd = w_nominal + w_coupling_ff + w_residual`

其中：

- `w_nominal`：SE(3) 位置/姿态跟踪及重力补偿；
- `w_coupling_ff`：由机械臂构型、速度、加速度和载荷模型得到的六维反作用前馈；
- `w_residual`：L1/INDI 对模型误差、气动、摩擦、时延和接触扰动的在线估计。

## 6. 第一项控制改造的决定

第一项改造应是 **Dynamic Coupling Compensation (DCC) v1**，而不是直接上 whole-body MPC，也不是单纯调大 PID。

### 6.1 DCC v1 内容

1. 保持现有反馈增益不变，保证与冻结基线可归因比较；
2. 将 UAV 与机械臂参考命令改成 jerk-limited S-curve，消除人为设定值阶跃；
3. 从 Isaac Lab 每个刚体的质量、CoM位置和速度计算整机线动量与角动量；
4. 用带限差分估计内部动量变化率，生成六维 coupling wrench 前馈；
5. 保留当前静态 `r_com × thrust` 补偿，但避免与动态项重复计算；
6. 对补偿力/力矩设置低通、slew-rate 和幅值限制，并记录被限幅比例；
7. 输出独立日志：CoM、CoM速度、估计耦合力/力矩、姿态误差、位置误差和四电机裕量。

### 6.2 为什么它是第一步

- 它直接针对机械臂动作造成的确定性扰动；
- Isaac Sim 已提供全刚体真值，便于先验证公式和符号；
- 不改变反馈控制器，能够做干净的 baseline / DCC 消融；
- 如果先上 L1，适应器会把可预测的机械臂反作用也当作未知扰动，所需带宽更高、噪声与延迟风险更大；
- 如果先上 MPC，尚未稳定的接触模型会污染整机模型，调试面过大。

### 6.3 后续顺序

1. **DCC v1**：平滑参考 + 动量/质心动态前馈；
2. **INDI attitude**：快速抑制剩余机械臂反力矩；
3. **L1 position augmentation**：补偿外力、载荷和模型误差；
4. **CoM-aware allocator**：按照实时 CoM/转动惯量更新电机分配；
5. **End-effector-centric whole-body MPC**：在真实接触、摩擦和载荷模型通过后实施。

## 7. A/B 验收设计

固定同一资产、同一挂载、同一机械臂轨迹和随机种子，至少比较：

- UAV position peak / RMS error；
- roll/pitch/yaw peak / RMS error；
- 2% settling time；
- 四电机推力峰值、RMS和饱和占比；
- compensation wrench 峰值及滤波相位滞后；
- 机械臂端点轨迹误差；
- 抓取后载荷状态。

第一阶段目标建议：

- 将当前 arm-motion UAV 最大位置误差从 32.1 mm 降至 20 mm 以下；
- 最终误差保持 15 mm 以下；
- 姿态峰值至少下降 40%；
- 电机饱和时间不增加；
- 抬升量保持不低于 120 mm；
- 可视化中不出现明显二次摆动。

此外必须单独测三组轨迹：慢速同路径、当前速度、2 倍关节速度。只有在速度增加后仍保持收益，才能证明动态补偿有效，而不是重新调参碰巧匹配某一条轨迹。

## 8. 反方审查与限制

最强反对意见是：当前成功抓取采用 visual-only attachment，物理方块质量和接触力没有进入系统；因此现阶段的晃动主要来自参考阶跃和机械臂本体耦合，不能据此宣称算法已经解决真实载荷/接触问题。

另外，论文中的 HI-ARM 是形变四旋翼，Flying Hand 是 fully-actuated hexarotor；两者均不能逐行移植。真正可迁移的是控制结构，而不是原论文参数。L1 与 INDI 都依赖采样、滤波和执行器延迟匹配；在 60 Hz 仿真主循环上直接照搬 200–400 Hz 实机参数可能失稳，必须先做离散时间频宽设计。

## 9. 检索与证据说明

检索日期：2026-11-05。检索范围包括 FAST Lab/浙江大学官方页面、微分智飞官网、Nature Communications、RSS、IEEE/ICRA、IEEE Transactions、Control Engineering Practice、arXiv 和开放论文全文。检索式覆盖 `aerial manipulator`, `center of mass compensation`, `variable inertia`, `coupling disturbance`, `L1 adaptive`, `INDI`, `disturbance observer`, `whole-body MPC` 及高飞/FAST Lab 组合词。

优先纳入有实机实验、明确动力学/控制方程或消融对比的论文；仅仿真、营销网页和二手摘要只用于补充，不作为主要结论的唯一证据。本报告不是 PRISMA 系统综述，也没有声称检索穷尽全部文献。

## 10. 主要来源

1. Wu, Y., et al. (2026). *Hand-like Autonomous Flying Robot for Airborne Grasping and Interaction*. Nature Communications. https://www.nature.com/articles/s41467-026-68967-3
2. He, G., et al. (2025). *Flying Hand: End-Effector-Centric Framework for Versatile Aerial Manipulation Teleoperation and Policy Learning*. RSS 2025. https://arxiv.org/abs/2504.10334
3. Wu, Z., et al. (2022). *L1 Adaptive Augmentation for Geometric Tracking Control of Quadrotors*. ICRA. https://doi.org/10.1109/ICRA46639.2022.9811946
4. Smeur, E. J. J., et al. (2018). *Cascaded Incremental Nonlinear Dynamic Inversion for MAV Disturbance Rejection*. Control Engineering Practice, 73, 79–90. https://doi.org/10.1016/j.conengprac.2018.01.003
5. Tal, E., & Karaman, S. (2020). *Accurate Tracking of Aggressive Quadrotor Trajectories Using INDI and Differential Flatness*. IEEE TCST. https://doi.org/10.1109/TCST.2020.3001117
6. Li, Z., et al. (2025). *Coupling Disturbance Modeling and Compensation for Aerial Manipulator in Highly Dynamic Motion*. IEEE Transactions on Cybernetics, 55(1), 124–135. https://doi.org/10.1109/TCYB.2024.3476124
7. Zhang, G., et al. (2024). *Robust Control of an Aerial Manipulator Based on a Variable Inertia Parameters Model*. https://arxiv.org/abs/2401.04316
8. Fresk, E., Wuthier, D., & Nikolakopoulos, G. (2017). *Generalized Center of Gravity Compensation for Multirotors with Application to Aerial Manipulation*. https://www.diva-portal.org/smash/get/diva2:1185610/FULLTEXT01.pdf
9. Alothman, Y., et al. (2024). *Adaptive Incremental Nonlinear Dynamic Inversion Control for Aerial Manipulators*. Aerospace, 11(8), 671. https://doi.org/10.3390/aerospace11080671
10. Shi, R., et al. (2021). *A Novel Aerial Manipulator System Compensation Control Based on ADRC and Backstepping*. Scientific Reports, 11, 22324. https://doi.org/10.1038/s41598-021-01628-1
11. Lee, D., et al. (2020). *Aerial Manipulation Using Model Predictive Control for Opening a Hinged Door*. https://arxiv.org/abs/2003.08256
12. Ollero, A., et al. (2022). *Past, Present, and Future of Aerial Robotic Manipulators*. IEEE Transactions on Robotics, 38(1), 626–645. https://doi.org/10.1109/TRO.2021.3084395
13. FAST Lab. *Fei Gao profile*. https://zju-fast-lab.github.io/author/fei-gao-%E9%AB%98%E9%A3%9E/
14. 微分智飞（杭州）科技有限公司. https://diffrobot.com/

## AI 辅助说明

本报告使用 AI 辅助检索、文献筛选和技术综合。关键算法与定量结果均尽量回到论文全文、DOI 元数据或官方机构页面核对；仍需在正式论文引用或硬件部署前由项目人员复核原始文献与控制稳定性条件。
