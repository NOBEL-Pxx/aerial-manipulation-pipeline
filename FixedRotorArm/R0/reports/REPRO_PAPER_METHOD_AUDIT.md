# REPRO_PAPER_METHOD_AUDIT — 两篇目标论文的方法与代码对应审计

- 审计时间：2026-11-27（UTC+8）
- 目的：把“论文写了什么、代码能支撑什么、哪些只能独立实现”分开记录，给 R0.3–R0.6 设定不可越界的口径。
- 结论：论文 1 有官方代码，但许可证/版本对应未闭合；论文 2 **未发现官方代码**，任何实现都必须标 `INDEPENDENT_PAPER_REIMPLEMENTATION`，不得标 `OFFICIAL_CODE_REPRODUCED`。

---

## 1. 两篇论文的基本定位

| 项目 | 论文 1 | 论文 2 |
|---|---|---|
| 标题 | Whole-Body Integrated Motion Planning for Aerial Manipulators | Contact-Aware Incremental Model Predictive Control for an Underactuated Aerial Manipulator |
| 作者 | Weiliang Deng, Hongming Chen, Biyu Ye, Haoran Chen, Ziliang Li, Ximin Lyu | Darwin Liu, Tamas Keviczky, Sihao Sun |
| 发表 | IEEE T-RO, Vol. 41, pp. 6661–6679, 2025；DOI `10.1109/TRO.2025.3626619` | arXiv:2609.11661v1，2026-09-10；8 pages；CC BY-NC-ND 4.0 |
| 机构 | 中山大学 SYSU-HILAB | TU Delft, Faculty of Mechanical Engineering |
| 系统 | 四旋翼 + 3-DoF 并联 delta（3-RSS）；整机 9 DoF（6 机体 + 3 末端平移） | 四旋翼 + 1-DoF 刚性单连杆臂；5-DoF 末端位姿（臂轴自转不可控） |
| 核心 | 全身一体化**运动规划**：MINCO + JPS + 安全多面体 + 学习引导 + 非线性优化 | **接触感知 NMPC + 全身 INDI**：末端位置/法向力跟踪 + 扰动抑制 |
| 是否接触力控制 | **否**。规划器只生成轨迹；论文的实机技能含接触，但代码默认不是力控制闭环 | **是**。接触力模型、法向力估计、CA-NMPC、INDI 级联 |
| 官方代码 | `https://github.com/SYSU-HILAB/am-planner`，commit `7ea9a0a4...` | **未发现**官方代码链接/仓库；只能独立实现 |

---

## 2. 论文 1：方法与代码对应

### 2.1 系统模型

- 四旋翼机体 6 DoF + delta 末端 3 个平移 DoF，共 9 DoF。
- 动力学用 Newton–Euler；把整机当刚体，delta 臂动态按**准静态**处理；末端外力/力矩进入模型。
- delta 几何参数：`upper_arm=0.100 m`、`lower_arm=0.160 m`、`staticR=0.08 m`、`dynar=0.025 m`、`BiasArmToBody=0.04 m`、`BoundArmZ=0.06 m`、`TaskArmZ=0.22 m`。
- 代码 `mass=0.98 kg` 只是 launch 参数，论文没有给出可核对的整机总质量；不能把它当论文实测总质量。
- URDF `arm.xacro` 有 10 个 joint：1 fixed + 9 revolute；9 个 revolute 中 3 个主动 `m1_1/m2_1/m3_1`，其余被动；主动关节 `effort=0, velocity=0`，`body` 无 `<inertial>`。**URDF 是显示/初始化模型，不是动力学真值。**

### 2.2 规划方法

论文与代码对应的主链：

1. **JPS3D** 在占据地图上搜索初始路径；`plan_manage` 发布 `Path`。
2. 沿路径生成**安全飞行多面体**（safe flight corridor）；`se3gcopter.h` 用多面体约束。
3. **MINCO** 参数化机体位置轨迹与 delta 末端位置轨迹；每段 5 阶多项式，段时长可优化。
4. 优化变量包括段时长、机体路径内点、delta 末端内点；目标含 jerk、时间、推力/速度/角速率/工作空间惩罚。
5. 机体姿态由差分平坦性从加速度与 yaw 反推；推力方向由 `a + g e_z` 给出。
6. 论文的学习引导（IL）用于给出初始解/引导点；主仓库默认非 IL 路径不依赖 DiT checkpoint。
7. 两层优化：第一层带约束/多面体；第二层去掉部分约束做二次优化（`MultiLayerOpt`）。

代码对应点：

| 论文概念 | 代码位置 |
|---|---|
| MINCO / 多项式轨迹 | `src/plan/traj_opt/include/se3gcopter/trajectory.h`、`se3gcopter.h` |
| 优化目标与约束 | `se3gcopter.h` 的 `objectiveFunc` / `objectiveFuncWithoutConstraints` |
| JPS 路径 | `src/plan/plan_manage` + `jps3d` |
| 轨迹发布 | `plan_manage.cpp::TrajToMsg`、`se3_planner.cc` |
| workspace 概率模型 | `weights/workspace_probability_weight.pth` + `workspace_model.h` |
| delta 运动学/显示 | `uam_sim/delta-display/.../arm.xacro` + C++ 闭式运动学 |
| 任务配置 | `launch/tasks.yaml`、`misc/{lift,write,pull,...}.yaml` |

### 2.3 约束与指标

代码中可核对的约束（按任务 YAML）：

| 参数 | 典型值 | 含义 |
|---|---|---|
| `VelMax` | 1.0（lift/write/pull）；5.0（grasp） | 机体速度上限 |
| `ThrustAccMin/Max` | 3.0 / 15.0 | 推力加速度上下界 |
| `BodyRateMax` | 1.5 | 机体角速率上限 |
| `ArmVelMax` | 0.15 | delta 末端速度上限 |
| `PenaltyPVTB` | `[1e8, 1e7, 1e7, 1e7]` | 位置/速度/推力/角速率惩罚权重 |
| `PenaltyArm` | `[1e6, 1e7, 1e3]` | 工作空间/速度/伸展惩罚 |
| `TotalT` | 20 s | 总时间参数 |
| `QdIntervals` | 96 | 时间离散 |

论文数值可核对性：

- Table I：Active Polyhedron Generation 的 `Utilization Rate`、`Final Cost`、`Distance`。
- Table II：不同 roll 角下 IL 变体的 `success rate`、`final cost`、`jerk`、`iteration time` 等；HTML 表头有残缺，必须回 PDF/正式版核对列定义。
- Table III：三种碰撞体积近似方法的三个场景成功率与平均迭代时间。
- 真实世界 9 技能：定性结果；写字末端误差中位数 `<3 cm`、抓取速度接近 `3 m/s` 等；**没有逐技能的规划时间、末端位姿误差、关节轨迹数值表**。

因此：

- `grasp`/`lift`/`write`/`pull` 的逐项论文目标值：**NOT_REPORTED**。
- 不得把我们的 `cost` 直接与论文 Table I/II/III 的 `Final Cost` 比较；表和任务的归一化/场景不同。
- 不得把 `cost` 叫“跟踪误差”。

### 2.4 任务入口与可复现性

| 技能 | 入口 | 状态 |
|---|---|---|
| grasp | `run_in_sim_grasp.launch` | 有；本阶段已跑通 |
| strike | `run_in_sim_strike.launch` + IL launch | 有；IL 依赖外部 checkpoint |
| lift | `run_in_sim_other.launch task:=lift` | 有；本阶段已跑通 |
| press | `task:=press` | 有；未跑 |
| write | `task:=write`（默认） | 有；本阶段未收敛 |
| push | `task:=push` | 有；未跑 |
| pull | `task:=pull` | 有；本阶段未收敛；实际加载 5 个点，不是 YAML 的 `num_points=4` |
| wind | 无 | **NOT_AVAILABLE** |
| cross | 无 | **NOT_AVAILABLE** |

### 2.5 论文 1 的硬边界

- 仓库默认运行是**规划器运行**，不是闭环动力学仿真；`simulator.xml` 的 `quadrotor_simulator_so3`、`so3_control`、`map_pcl` 被注释。
- 论文写 C++11，CMake 强制 C++14；按代码 C++14。
- 论文写 `SYSUHILAB/am-planner`（无连字符），实际可克隆地址是 `SYSU-HILAB/am-planner`。
- README 声称 MIT，但仓库无根 `LICENSE`；当前不能把该仓库当已明确 MIT 授权代码再分发。
- 仓库无 tag/release，论文未给 commit；只能确认“同一作者团队配套代码”，不能确认“某 commit 与 IEEE 正式版逐条对应”。

---

## 3. 论文 2：方法与可复现性

### 3.1 官方代码核查

已核查：

- arXiv abs/HTML/PDF：存在，v1 2026-09-10，8 pages，CC BY-NC-ND 4.0。
- 作者页面（Sihao Sun, TU Delft）列出论文，但未给代码链接。
- TU Delft Repository 有记录页，未发现代码仓库。
- 以标题、arXiv 号、作者名组合检索，未发现官方 GitHub/项目页。

结论：**`OFFICIAL_CODE_STATUS = NOT_FOUND`**。后续任何实现标：

```text
INDEPENDENT_PAPER_REIMPLEMENTATION
```

不得写：

```text
OFFICIAL_CODE_REPRODUCED
```

### 3.2 系统与状态

- 两刚体浮动多体：四旋翼基座 + 单连杆臂，1-DoF 铰链绕机体 `y_B` 轴；末端 5-DoF 位姿，臂轴自转不可控。
- 广义坐标：

\[
q=[p_b^\top,\ q_b^\top,\ \eta]^\top
\]

其中 `p_b` 3、四元数 4、关节角 1；`v=[v_b^\top,\ {}^B\omega_b^\top,\ \dot\eta]^\top` 7 维。
- 末端位置：

\[
p_e=p_b+R_{IB}(q_b)({}^{B}r_{br}+R_{BA}(\eta){}^{A}r_{re})
\]

- 动力学：

\[
M(q)\dot v+C(v,q)v+g(q)=\tau+J_E^\top f_c
\]

`M,C` 7×7；`τ=[t^\top, τ_b^\top, τ_η]^\top`；`J_E` 3×7；`f_c` 接触力。
- 硬件：基座 `0.808 kg`；臂+笔 `0.02 kg`、`20.5 cm`；斜置旋翼增加 yaw 权限；Vicon；Raspberry Pi 5；Agilicious；acados。
- 控制频率：NMPC `100 Hz`；INDI `500 Hz`；`N=20`，`dt=0.05 s`。

### 3.3 控制量

\[
u=[\omega_p^\top,\ \eta_{cmd}]^\top
\]

四旋翼转速 + 关节位置指令。**不是**关节力矩控制：硬件限制，臂用低层 PID 位置控制，NMPC 只给 `η_cmd`；论文明确把 `τ_η` 的 INDI 控制留作未来工作。

旋翼到机体力/力矩：

\[
[\tau_b^\top,\ {}^B t^\top]^\top=H(\omega_p\circ\omega_p)
\]

`H` 6×4 控制分配矩阵。

臂动态近似：

\[
\ddot\eta=k_{p,arm}(\eta_{cmd}-\eta)-k_{d,arm}\dot\eta
\]

论文 Table I：`k_{p,arm}=400`、`k_{d,arm}=30`。

### 3.4 基线 NMPC

- 状态 `x=[q,v]`；输入 `u`。
- 代价含基座位置/速度/姿态/角速度、关节角/角速度、末端位置、末端指向、控制 effort。
- 误差定义：

\[
e_{p,B}=p_b-p_{b,r},\quad e_v=v_b-v_{b,r}
\]

\[
e_{q,B}=[q_b^{-1}\otimes q_{b,r}]_{x:z},\quad e_\omega={}^B\omega_b-R_{BB_r}{}^{B_r}\omega_{b,r}
\]

\[
e_{\eta}=\eta-\eta_r,\quad e_{\dot\eta}=\dot\eta-\dot\eta_r
\]

\[
e_{p,E}=p_e-p_{e,r},\quad e_{n,E}=x_A-x_{A_r}
\]

- `x_A=R_IB(q_b)R_BA(η)[1,0,0]^T`。
- 基线**不建模接触力**；在接触任务中法向力跟踪会随参考穿透深度/调参变化。

### 3.5 CA-NMPC

- 先验表面：点 `\hat p_c`、外法向 `\hat e_n`。
- 力跟踪代价：

\[
e_{f,k}=\|f_{c,cost,k}\|_2-\|f_{c,r,k}\|_2
\]

- 预测力：

\[
f_{c,cost,k}=\max(0,\ i_{c,k}\hat f_n+k_{p,c}d_{pen,k})\hat e_n
\]

- 虚拟穿透深度：

\[
d_{pen,k}=(\hat p_c-p_{e,k})^\top\hat e_n
\]

- 参考穿透深度 `d_{pen,r,k}` 用参考轨迹算；接触激活 `i_{c,k}` 是 smoothstep：`d_{pen,r} <= -w_t` 为 0，`d_{pen,r}=0` 为 1，之后保持 1；`w_t=2 cm`。
- 动力学里的接触力：

\[
f_{c,dyn,k}=i_{c,k}f_{c,r,k}
\]

即用参考力做前馈；反馈由代价里的实时 `\hat f_n` 负责。
- `k_{p,c}=2.0`（Table I）。

### 3.6 外力估计

\[
\hat f_{ext}=R_{IB}(q_b)(m_{total}a_{fB}-t_{fB})
\]

\[
\hat f_n=\hat f_{ext}^\top\hat e_n,\quad
\hat f_p=\|(I-\hat e_n\hat e_n^\top)\hat f_{ext}\|_2
\]

假设接触时臂准静态，忽略臂动态；用滤波后的加速度与转速推力估计。

### 3.7 级联全身 INDI

- 一阶泰勒：

\[
\dot v=\dot v_0+M(q_0)^{-1}(\tau-\tau_0)+\gamma(\Delta x,\Delta f_c)+O(\|\Delta\|^2)
\]

- INDI 控制律：

\[
\begin{bmatrix}t\\ \tau_b\\ \tau_\eta\end{bmatrix}_{cmd}
=
\begin{bmatrix}t_f\\ \tau_{b,f}\\ \tau_{\eta,f}\end{bmatrix}
+M(q_f)
\begin{bmatrix}
\dot v_{b,mpc}-\dot v_{b,f}\\
{}^B\dot\omega_{b,mpc}-{}^B\dot\omega_{b,f}\\
\ddot\eta_{mpc}-\ddot\eta_f
\end{bmatrix}
\]

- 位置 INDI（式 16）：

\[
t_{cmd}=t_{f,out}+M_{11}(\dot v_{b,mpc}-\dot v_{b,f,out})
+M_{12}({}^B\dot\omega_{b,mpc}-{}^B\dot\omega_{b,f,out})
+M_{13}(\ddot\eta_{mpc}-\ddot\eta_{f,out})
\]

- 姿态 INDI（式 17）：

\[
\tau_{b,cmd}=\tau_{b,f,in}+M_{12}^\top(\dot v_{b,mpc}-\dot v_{b,f,in})
+M_{22}({}^B\dot\omega_{b,cmd}-{}^B\dot\omega_{b,f,in})
+M_{23}(\ddot\eta_{mpc}-\ddot\eta_{f,in})
\]

- 滤波：位置外环 `3 Hz`；姿态内环 `6 Hz`；均为二阶低通。
- `M` 分块 3×3；只依赖粗惯量估计，不依赖外部力/Coriolis/重力模型。
- 接触瞬间 INDI 的时间尺度分离假设会被破坏；论文承认这一点，并用增量控制的 ultimate boundedness 论证，但不是严格稳定性证明。

### 3.8 实验与指标

仿真：Simscape；法向弹簧-阻尼，摩擦为平滑 Coulomb，壁刚度比 `k_{p,c}` 大 6 个数量级。
实机：Vicon；斜置旋翼；Raspberry Pi 5；acados；NMPC 100 Hz，INDI 500 Hz。

变体：

- `CA-NMPC`：仅 NMPC，无 INDI；滑动时因摩擦力矩失稳/撞。
- `CA-NMPC-ATT-INDI`：仅姿态 INDI，旁路位置 INDI。
- `CA-NMPC-CINDI`：本文完整级联。
- `NMPC-CINDI`：接触 unaware 基线。
- `CA-NMPC-SOTA`：复现 [5] 的 contact-aware MPC。
- `HIC`：复现 [16] 的 hybrid impedance controller。

指标：

- 法向力跟踪 RMSE（N），只在接触激活 `>0.5` 的时间段算。
- 面内末端位置 RMSE（cm）。
- 末端姿态 RMSE（deg）。
- 峰值末端跟踪误差（cm）。
- 接触前瞬态/超调；参考穿透深度敏感性。

论文 Table II 的可核对数值（部分）：

| 轨迹/力 | 指标 | CA-NMPC-CINDI |
|---|---|---|
| V.8, 0.2 N | force RMSE | 0.063 ± 0.05 N |
| V.8, 0.5 N | force RMSE | 0.06 ± 0.06 N |
| V.8, 1 N | force RMSE | 0.06 ± 0.06 N；in-plane 2.01 ± 0.51 cm；attitude 0.71 ± 0.30 deg |
| I.8, 0.2 N | force RMSE | 0.09 ± 0.09 N |
| I.8, 0.5 N | force RMSE | 0.11 ± 0.10 N |
| I.8, 1 N | force RMSE | 0.14 ± 0.14 N；in-plane 1.97 ± 0.87 cm；attitude 0.78 ± 0.37 deg |

风扰：垂直白板 1 N，约 `5 m/s` 侧风；完整 CINDI 峰值末端误差 `11 cm`，ATT-INDI `20 cm`，约 `45%` 降低。
黑板：完整 CINDI 峰值 `8 cm`，ATT-INDI `13 cm`。

这些是论文报告值；R0.6 的独立实现若未达到同场景/同指标，不能写“复现成功”，只能写“独立实现结果与论文报告值的差异”。

### 3.9 未报告/不可直接复现项

| 项目 | 状态 |
|---|---|
| 官方代码 | **NOT_FOUND** |
| 补充材料/项目页 | 未发现代码链接 |
| NMPC 显式状态/控制约束 | 论文正文未给完整约束表；不能凭想象补 |
| 接触面刚度/摩擦系数具体值 | 论文只给模型形式与定性；未给全部数值 |
| 仿真/实机原始日志 | 未公开 |
| 传感器噪声/滤波具体实现 | 只给截止频率，未给离散滤波器系数 |
| 实机硬件细节 | 只给质量/臂长/机载计算机；电机/桨/伺服型号未全给 |

---

## 4. 两篇论文的构型差异（迁移前必须保留）

| 维度 | 论文 1 | 论文 2 | 我们的目标构型 |
|---|---|---|---|
| 机械臂 | 3-DoF 并联 delta（3-RSS），末端 3 平移 | 1-DoF 刚性单连杆，绕 `y_B` | 固定旋翼四旋翼 + **3 关节抽象臂** |
| 整机 DoF | 9（6+3） | 7 维广义速度（6+1） | 需在 R0.5 独立定义 |
| 任务 | 运动规划，输出轨迹 | 接触控制，输出转速/关节指令 | 先无接触迁移，后谈接触 |
| 接触力 | 不建模 | CA-NMPC + 外力估计 + INDI | R0.5 不称接触力复现 |
| 代码 | 有官方仓库 | 无官方代码 | 只能独立实现 |

**硬边界**：

1. 不能把论文 1 的规划轨迹直接称为“接触力控制复现”。
2. 不能把论文 2 的独立实现称为“官方代码复现”。
3. 不能把论文 1 的 3-DoF delta 结果直接外推到我们的 3 关节臂；R0.5 必须单独建适配层并检查质量/惯量、关节限幅、四电机分配、电机一阶响应、浮动基座动力学。
4. 不能把论文 2 的 1-DoF 单连杆模型直接改成 3 关节后宣称“同模型复现”；R0.6 先建作者对应的单关节模型。

---

## 5. 方法审计结论

- 论文 1：方法/代码对应关系可追踪到具体文件；但**许可证、commit 与正式版逐条对应、IL 端到端**未闭合。R0.3 只证明 `grasp`/`lift` 的规划器可运行。
- 论文 2：方法链（CA-NMPC → 外力估计 → 位置 INDI → 姿态 INDI）在论文中闭合，但**无官方代码**；任何数值比较必须标注独立实现，并报告差异。
- 两篇论文的“规划”与“接触控制”不是同一层能力；R0 的后续报告必须逐项标注 `ORIGINAL_CODE_RUN` / `INDEPENDENT_PAPER_REIMPLEMENTATION` / `PLATFORM_TRANSFER`。
