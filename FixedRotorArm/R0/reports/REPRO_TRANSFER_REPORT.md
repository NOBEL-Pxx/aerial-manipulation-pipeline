# REPRO_TRANSFER_REPORT — R0.5 / R0.6 迁移与第二篇复现准备

- 记录时间：2026-11-27（UTC+8）
- 本文件是**状态报告**，不是迁移成功的实验报告。
- 当前结论：
  - **R0.5：NOT_STARTED（BLOCKED_BY_R0.3）**。作者原始任务只完成 `grasp`/`lift` 的规划器运行，`write`/`pull` 无轨迹；尚未满足“原始代码复现通过后开始”的前置条件。
  - **R0.6：PAPER_EXTRACTED / NO_OFFICIAL_CODE / IMPLEMENTATION_NOT_STARTED**。方法已提取，作者对应的单关节模型和控制器均未建立。
- 证据类型：本文件没有跨平台迁移结果；所有未运行项都明确标 `NOT_STARTED`，不伪造数值。

---

## 1. R0.5 的前置条件核对

| 前置条件 | 实际状态 | 是否满足 |
|---|---|---|
| 作者原始代码复现通过 | `grasp`、`lift` 规划器通过；`write`、`pull` 无轨迹 | **否** |
| 有闭环控制器/被控对象 | 默认 launch 无 `so3_control`/`quadrotor_simulator_so3` | **否** |
| 有可用的 MuJoCo 三关节模型 | 已有 `models/fra_model.xml`（P14 资产，3 hinge：`j0/j1/j2`，机体质量 1.60 kg，臂 0.30+0.25 kg） | 有模型，但未与本任务对齐 |
| 有规划器输出到 MuJoCo 的适配层 | 无 | **否** |
| 有冻结的无接触任务 | 无 | **否** |

因此 R0.5 不启动。先把 `write`/`pull` 的“是否可复现”判定清楚，再谈迁移；否则会把作者的规划失败误当成“我们的平台问题”。

---

## 2. 目标构型与作者构型的差异（迁移时必须保留）

| 维度 | 作者 AM-Planner | 我们的 MuJoCo 目标 |
|---|---|---|
| 机体 | 四旋翼，论文未给可核对总质量；launch `mass=0.98 kg` | `fra_model.xml`：base `1.60 kg`，diaginertia `0.035/0.035/0.055` |
| 机械臂 | 3-DoF 并联 delta（3-RSS），末端 3 平移 | 3 hinge 串联：`j0` 绕 z、`j1` 绕 x、`j2` 绕 x |
| 臂质量 | 代码无独立臂质量参数；整机 `mass=0.98 kg` | `0.30 kg` + `0.25 kg`，两段各 `0.21 m` |
| 末端 | delta 末端位置，body frame | `ee_site`，两段串联末端 |
| 执行器 | 论文 delta 主动关节；URDF `effort=0/velocity=0` | MuJoCo 无 actuator；`j0/j1/j2` 只有 damping/armature |
| 接触 | 默认规划不含接触 | 模型中有 `wall`，但 R0.5 先做无接触 |

**硬边界**：不能把 delta 的 3 平移末端直接当作 3 个串联关节角；必须做独立运动学适配，并明确“这是抽象三关节，不是作者 delta 的等价复现”。

---

## 3. R0.5 适配层设计（只设计，未实现）

### 3.1 输入/输出

输入：

- `/trajectory`：机体位置 `p_b(t)`、yaw；由差分平坦性可推姿态/推力，但 R0.5 只把 `p_b(t)` 与 `yaw(t)` 作为参考。
- `/trajectory_arm`：body frame 下 delta 末端位置 `p_a(t)`。

输出（给 MuJoCo 目标构型）：

- 机体浮动基座参考：`p_b(t)`、`R_IB(t)`（先由 yaw + 平飞近似，或由作者加速度反推的姿态，需明确口径）。
- 三关节参考：`q_arm(t)=[j0,j1,j2]`，由 `p_a(t)` 相对机体臂根做 IK。
- 关节速度/加速度：由 `q_arm(t)` 数值微分，不能直接拿 delta 末端速度当关节速度。
- 参考力/力矩：可选，先不做；R0.5 只做运动学参考，不做接触力。

### 3.2 需要单独检查的物理量

| 检查 | 方法 | 当前状态 |
|---|---|---|
| 飞行器质量/惯量 | 读 `fra_model.xml` 的 `<inertial>`；与作者 launch `mass` 分开 | NOT_RUN |
| 机械臂运动学 | 3R 串联正解/逆解；检查可达工作空间 | NOT_RUN |
| 关节力矩/速度限制 | MuJoCo `jnt_range`、`jnt_vel` 未定义；需另设限制，不能凭空宣称 | NOT_RUN |
| 四电机分配 | 目标模型无旋翼 actuator；需另建 4 旋翼力/力矩映射 | NOT_RUN |
| 电机一阶响应 | 目标模型无电机；需另加一阶环节 | NOT_RUN |
| 浮动基座动力学 | `freejoint` + `mj_step`；检查自由基座与规划参考的耦合 | NOT_RUN |
| 规划轨迹 vs 闭环跟踪 | 需要控制器；当前无 | NOT_RUN |

### 3.3 迁移阶段门槛（必须先过）

1. **T0 纯运动学回放**：把作者 `p_b(t)`、`p_a(t)` 采样到 MuJoCo 目标模型，只做 `mj_forward`，不做闭环；检查 IK 是否存在、关节轨迹是否连续、末端是否到达参考。
2. **T1 浮动基座开环**：给基座 `qpos` 直接赋参考，检查模型是否自洽、是否有穿模/接触；这只验证几何，不是动力学跟踪。
3. **T2 无接触闭环**：加一个最小位置/姿态控制器，让目标模型跟踪 `p_b(t)`；报告跟踪误差。没有这一步，不能叫“迁移成功”。
4. **T3 接触任务**：只有 T2 通过，才讨论接触；且不能把 AM-Planner 的规划结果说成“接触力控制复现”。

当前 T0–T3 全部 `NOT_STARTED`。

---

## 4. R0.5 验收表（空）

| 项目 | 要求 | 实测 | 结论 |
|---|---|---|---|
| 机体质量/惯量 | 与目标模型一致，且不混用作者 `mass` | NOT_RUN | — |
| 臂质量/质心 | 两段 0.30/0.25 kg，长度 0.21/0.21 m | NOT_RUN | — |
| 三关节 IK 可达率 | 对 `grasp`/`lift` 全轨迹采样 | NOT_RUN | — |
| 关节速度 | 与自设限制比较 | NOT_RUN | — |
| 关节力矩 | 与自设限制比较 | NOT_RUN | — |
| 四电机分配 | 4  rotor → 力/力矩，检查饱和 | NOT_RUN | — |
| 电机一阶响应 | 时间常数、延迟 | NOT_RUN | — |
| 浮动基座动力学 | 自由基座，不用“固定基座”替代 | NOT_RUN | — |
| 无接触闭环跟踪 | 位置/姿态 RMSE | NOT_RUN | — |
| 接触任务 | 不在 R0.5 声称 | NOT_RUN | — |

---

## 5. R0.6 第二篇论文：已完成与未完成

### 5.1 已完成（文本/方法层）

- 论文元数据：arXiv:2609.11661v1，2026-09-10，8 pages，6 figures；作者 Darwin Liu、Tamas Keviczky、Sihao Sun；TU Delft。
- 官方代码：**未发现**；作者页/TU Delft Repository/GitHub 检索均无代码链接。
- 方法链已提取：四旋翼 + 1-DoF 臂；`q=[p_b,q_b,η]`、`v=[v_b,ω_b,η_dot]`；NMPC `u=[ω_p,η_cmd]`；CA 力模型；外力估计；位置/姿态 INDI；100 Hz/500 Hz；N=20，dt=0.05 s。
- 关键参数表已提取：`Q_p,E=200 I3`、`Q_n,E=200 I3`、`Q_p,B=diag(0.2,0.2,0.5)`、`Q_q,B=diag(0.5,0.5,100)`、`Q_v=I3`、`Q_ω=I3`、`Q_η=1e-3`、`Q_ηdot=0.1`、`Q_f=2.0`、`Q_u=diag(0.6,0.6,0.6,0.6,1)`、`kp_arm=400`、`kd_arm=30`、`kp_c=2.0`、`kq_red=120`、`kq_yaw=80`、`K_Ω=diag(25,25,20)`。
- 论文指标：force RMSE、in-plane EE pos RMSE、EE attitude RMSE；风扰峰值误差；黑板峰值误差。

### 5.2 未完成（代码/模型层）

| 项目 | 状态 | 说明 |
|---|---|---|
| 作者对应单关节模型 | **NOT_STARTED** | 不能直接用三关节 `fra_model.xml` |
| 四旋翼 + 单连杆动力学 | **NOT_STARTED** | 需要 `M(q)`、`C`、`g`、`J_E`、`H` |
| 接触力模型 | **NOT_STARTED** | 需按论文式 (9)(10) 建；`w_t=2 cm` |
| NMPC 状态/控制/约束 | **PARTIAL_EXTRACTED** | 状态/控制/代价已提取；显式约束集未完整报告 |
| INDI 更新律 | **EXTRACTED** | 式 (14)(16)(17)；滤波 3/6 Hz |
| 接触建立/保持/撤离 | **NOT_EXTRACTED** | 论文未给完整时间参数 |
| 实验参数/采样周期 | **EXTRACTED** | 100 Hz NMPC，500 Hz INDI，N=20，dt=0.05 |
| 官方源码 | **NOT_FOUND** | 只能标 `INDEPENDENT_PAPER_REIMPLEMENTATION` |

### 5.3 R0.6 下一步（按顺序）

1. 建**单关节** MuJoCo 模型：基座 0.808 kg、臂+笔 0.02 kg、臂长 20.5 cm、绕 `y_B` 铰链；不要先改成三关节。
2. 实现 `M(q)`、`C(v,q)v`、`g(q)`、`J_E`、`H`；用 MuJoCo 的 `mj_fullM`/`mj_forward` 做数值互验。
3. 实现基线 NMPC（无接触）与 CA-NMPC（式 9/10）；用 acados 或等价 QP 求解器；记录求解时间、约束违反。
4. 实现外力估计（式 11/12）与 INDI 级联（式 14/16/17）；先做 100 Hz 级仿真，再上 500 Hz。
5. 复现 Table II 的 `V.8/I.8, 0.2/0.5/1 N` 场景；报告 force RMSE、in-plane RMSE、attitude RMSE、峰值误差。
6. 所有结果标 `INDEPENDENT_PAPER_REIMPLEMENTATION`；如与论文差异大，写差异来源，不调参硬凑。

---

## 6. 结论

- R0.5：**未启动**，不是“迁移失败”；是前置条件未满足。
- R0.6：**方法审计与参数提取完成，模型/控制器未实现**；无官方代码，任何数值结果只能是独立实现。
- 本报告不提供任何跨平台迁移数值，避免把“设计”写成“结果”。
