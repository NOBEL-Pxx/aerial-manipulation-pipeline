# R2 CA-NMPC 完整方法规格（论文重建版）

日期：2026-11-28  
论文：Darwin Liu, Tamas Keviczky, Sihao Sun, “Contact-Aware Incremental Model Predictive Control for an Underactuated Aerial Manipulator”, arXiv:2609.11661v1, 2026-09-10；IEEE RA-L 2026, DOI `10.1109/LRA.2026.3748692`  
实现状态：`INDEPENDENT_PAPER_REIMPLEMENTATION`，当前 `PAPER_INSPIRED_MODEL_ONLY` + `G0_ADVANCED_PARTIAL`；没有官方代码。

本文件只提取论文能核对的公式、状态、参数和接口。每一项都带状态标签；没有标签的数值不得当作作者参数。

## 1. 机器人构型

- 四旋翼基座 + 刚性单连杆 + 1-DoF hinge，关节绕 `y_B`。
- 关节范围 `[-2π/3, 2π/3]`。
- 基座质量 0.808 kg；连杆含末端 0.02 kg；连杆长度 0.205 m；总质量 0.828 kg。
- 末端五个自由度可控；绕臂轴的自转不可控。
- 论文真机有倾斜旋翼以增加滑移时的 yaw authority；倾角与几何未给。

坐标系：

- `Σ_I` 惯性系；`Σ_B` 机体系；`Σ_A` 臂系。
- 广义坐标 `q=[p_b^T, q_b^T, η]^T`，`p_b` 为基座位置，`q_b` 为 `[qw,qx,qy,qz]`，`η` 为关节角。
- 广义速度 `v=[v_b^T, {}_Bω_b^T, η̇]^T`。
- `q̇=E(q)v`，`E=blkdiag(I3, 0.5 Λ(q_b), 1)`。

末端位置：

`p_e = p_b + R_IB(q_b)({}_B r_br + R_BA(η) {}_A r_re)`

末端 Jacobian `J_E` 将 `v` 映射到 `ṗ_e`。

## 2. 多体动力学

约束一致动力学（projected Newton–Euler）：

`M(q) v̇ + C(v,q)v + g(q) = τ + J_E^T f_c`

其中：

- `M,C ∈ R^{7×7}`；`g` 为重力项；
- `τ=[t^T, τ_b^T, τ_η]^T`，`t=R_IB(q_b) {}_B t` 为惯性系推力，`τ_b` 为机体力矩，`τ_η` 为关节力矩；
- `f_c` 为惯性系接触力。

控制输入：

`u=[ω_p^T, η_cmd]^T`

`ω_p` 为四个螺旋桨转速；`η_cmd` 为关节低级 PID 的位置指令。论文明确不使用关节力矩控制。臂动力学在 NMPC 中近似为：

`η̈ = k_p,arm(η_cmd - η) - k_d,arm η̇`

`k_p,arm=400`，`k_d,arm=30`。

螺旋桨到机体 wrench 的分配：

`[τ_b^T, {}_B t^T]^T = H(ω_p ∘ ω_p)`

`H ∈ R^{6×4}` 来自 [21]；论文没有列 `H` 的数值。本阶段 `H` 仍未实现。

## 3. NMPC 误差与权重

误差定义：

- `e_p,B = p_b - p_b,r`
- `e_v = v_b - v_b,r`
- `e_q,B = [q_b^{-1} ⊗ q_b,r]_{x:z}`（四元数向量部）
- `e_ω = {}_Bω_b - R_{BB_r} {}_Bω_b,r`
- `e_η = η - η_r`
- `e_η̇ = η̇ - η̇_r`
- `e_p,E = p_e - p_e,r`
- `e_n,E = x_A - x_A,r`，`x_A=R_IB(q_b)R_BA(η)[1,0,0]^T`
- `u_eff=[ω_p^T, η̈]^T`

Table I 权重：

| 权重 | 值 | 状态 |
|---|---|---|
| `Q_p,E` | `200 I3` | `EXPLICIT_IN_PAPER` |
| `Q_n,E` | `200 I3` | `EXPLICIT_IN_PAPER` |
| `Q_p,B` | `diag([0.2,0.2,0.5])` | `EXPLICIT_IN_PAPER` |
| `Q_q,B` | `diag([0.5,0.5,100])` | `EXPLICIT_IN_PAPER` |
| `Q_v` | `I3` | `EXPLICIT_IN_PAPER` |
| `Q_ω` | `I3` | `EXPLICIT_IN_PAPER` |
| `Q_η` | `1e-3` | `EXPLICIT_IN_PAPER` |
| `Q_η̇` | `0.1` | `EXPLICIT_IN_PAPER` |
| `Q_f` | `2.0` | `EXPLICIT_IN_PAPER` |
| `Q_u` | `diag([0.6,0.6,0.6,0.6,1])` | `EXPLICIT_IN_PAPER` |

论文说明：MPC 代价由末端位置、指向和 yaw 权重主导；基座位置、roll/pitch、关节角权重很小但保留，以证明可显式跟踪基座/姿态；保留高 heading 权重避免臂竖直时奇异。

NMPC 时域：`N=20`，`dt=0.05 s`，100 Hz。终端代价与 stage 代价同形式；论文没有给出终端权重的单独数值，按 Table I 处理为 `ASSUMED_SAME_AS_STAGE`。

## 4. 接触感知 NMPC

已知先验表面：点 `p̂_c` 与向外单位法向 `ê_n`（从表面指向自由空间）。

力跟踪代价：

`e_f,k = ||f_c,cost,k||_2 - ||f_c,r,k||_2`

预测接触力：

`f_c,cost,k = max(0, i_c,k f̂_n + k_p,c d_pen,k) ê_n`

其中：

- `f̂_n` 为当前法向力估计；
- `d_pen,k=(p̂_c - p_e,k)^T ê_n` 为“虚拟穿透深度”；
- `k_p,c=2.0` 是力/长度调参增益，不是真实刚度；
- 末端非柔性，实际不穿透表面；`d_pen` 只是建模量。

参考穿透：

`d_pen,r,k=(p̂_c - p_e,r,k)^T ê_n`

接触激活 `i_c,k`：由参考穿透 `d_pen,r,k` 的 smoothstep 给出；`d_pen,r ≤ -w_t` 时为 0，到 0 时平滑升到 1，之后保持 1；`w_t=0.02 m`。`i_c` 由参考轨迹和表面先验规划，激活时刻在任务空间计划中固定。

动力学约束中的接触力与代价中的接触力分开：

`f_c,dyn,k = i_c,k f_c,r,k`

即直接把参考力作为前馈，不用弹簧模型；预测模型预期稳态接触力，不依赖末端位置。实际力误差由代价项 (9) 用实时 `f̂_n` 闭环修正。

## 5. 外力估计器

假设接触时臂准静态，忽略臂动力学。惯性系外力估计：

`f̂_ext = R_IB(q_b)(m_total {}_B a_f - {}_B t_f)`

- `m_total` 为总质量；
- `{}_B a_f` 为滤波后的机体系加速度计比力；
- `{}_B t_f` 为由滤波后转速估计的机体系推力。

法向与面内分量：

`f̂_n = f̂_ext^T ê_n`

`f̂_p = ||(I - ê_n ê_n^T) f̂_ext||_2`

论文明确：真机没有专用 F/T 传感器；控制器只用估计值。墙面实验中用环境侧 Bota SenseOne F/T 传感器做离线验证，不进入控制器。倾斜面验证时从真值中减去估算的旋翼下洗压力。

## 6. 级联 whole-body INDI

把动力学写成 `v̇ = φ(x,τ,f_c)`，在上一采样点 `(x_0,τ_0,f_c,0)` 一阶展开：

`v̇ = v̇_0 + M(q_0)^{-1}(τ-τ_0) + γ(Δx,Δf_c) + O(||Δ||²)`

`γ = ∂φ/∂x|_0 Δx + ∂φ/∂f_c|_0 Δf_c`。

INDI 时间尺度分离假设下忽略 `γ`；把 `v̇` 替换为 NMPC 最优轨迹第一个预测步的数值微分 `v̇_mpc`；对上一采样量滤波：

`[t; τ_b; τ_η]_cmd = [t_f; τ_b,f; τ_η,f] + M(q_f)[v̇_b,mpc - v̇_b,f; {}_Bω̇_b,mpc - {}_Bω̇_b,f; η̈_mpc - η̈_f]`

`M` 按 `[v_b, ω_b, η̇]` 分块：

`M = [[M11,M12,M13],[M12^T,M22,M23],[M13^T,M23^T,M33]]`

论文指出 `M` 只依赖臂构型，INDI 对外力/Coriolis/重力模型误差鲁棒，只需粗略惯量。接触瞬间 `f_c` 在采样间隔内跳到有限值，违反时间尺度分离；论文把它归入“突加扰动/结构损伤”类，增量控制仍保持最终有界。

### 6.1 位置 INDI

`t_cmd = t_f,out + M11(v̇_b,mpc - v̇_b,f,out) + M12({}_Bω̇_b,mpc - {}_Bω̇_b,f,out) + M13(η̈_mpc - η̈_f,out)`

滤波：二阶低通，`f_cut,out=3 Hz`。`{}_B t_f,out` 由滤波转速经 (7) 得到。

给定 `t_cmd`，用 tilt-prioritized attitude controller [24] 生成 `{}_Bω̇_b,cmd`，送入姿态 INDI。

### 6.2 姿态 INDI

`τ_b,cmd = τ_b,f,in + M12^T(v̇_b,mpc - v̇_b,f,in) + M22({}_Bω̇_b,cmd - {}_Bω̇_b,f,in) + M23(η̈_mpc - η̈_f,in)`

滤波：二阶低通，`f_cut,in=6 Hz`；`τ_b,f,in` 同样由滤波转速经 (7) 得到。

得到 `t_cmd`、`τ_b,cmd` 后，按标准四旋翼流程转成转速指令。关节力矩本可由 (14) 推出，但硬件不能直接力矩控制，论文不实现；`η_cmd` 直接取 NMPC 输出。

### 6.3 层间接口

- 外环 CA-NMPC：100 Hz，输出 `v̇_mpc`、`ω̇_mpc`、`η̈_mpc`、`η_cmd`。
- 位置 INDI：500 Hz，输出 `t_cmd` 与 `ω̇_b,cmd`。
- 姿态 INDI：500 Hz，输出 `τ_b,cmd`。
- 控制分配：`ω_p,cmd`。
- 传感器：IMU、ESC、臂编码器、MoCap、EKF；外力估计器用滤波后的加速度与转速。
- 论文承认一个层间不匹配：位置 INDI 生成期望姿态，而 NMPC 的角速度参考对外力不感知，持续扰动下会有渐近跟踪偏差。

## 7. 仿真与实验定义

- 仿真：MATLAB Simscape Multibody。
- 接触：弹簧-阻尼 + 平滑接触过渡；摩擦：平滑 Coulomb，零相对速度附近连续过渡；墙面近似刚性，刚度比 `k_p,c` 高六个数量级。
- 真机：Vicon、Agilicious、Raspberry Pi 5；NMPC 用 acados；100 Hz NMPC / 500 Hz INDI。
- 任务：垂直/45° 倾斜白板上的 figure-eight；参考力 1 N，另测 0.2/0.5 N；黑板粉笔 1 N；5 m/s 侧风。
- Table II 指标：力 RMSE、面内末端位置 RMSE、末端姿态 RMSE；力 RMSE 只在接触激活 `i_c>0.5` 的时间段计算。
- 对照：CA-NMPC-CINDI（完整）、CA-NMPC-ATT-INDI（去掉位置 INDI）、CA-NMPC（无 INDI）、CA-NMPC-SOTA（[5] 的重实现）、HIC（[16] 的重实现）。论文报告 CA-NMPC 单独在滑移时 crash；CA-NMPC-ATT-INDI 与 CINDI 都能完成，CINDI 的面内位置误差更小；风扰下 CINDI 峰值误差 11 cm，ATT-INDI 20 cm。

## 8. 重建缺口

| 缺口 | 影响 | 处理 |
|---|---|---|
| `H` 矩阵与旋翼几何 | 无法复现真实推力/力矩分配 | 几何 `H` 已测（±0.35 m 方形、无倾角）；论文 `H` 仍需从 [21] 或硬件参数重建 |
| 基座/臂惯量、根部 offset | 无法精确复现 `M(q)` | 当前模型用假设几何；G0 已过质量/质心，但惯量仍非论文 CAD |
| 电机饱和/动态 | 无法复现真实执行器 | 已加合成 `general` 执行器（`τ=0.05 s`、0–4 N）；不是论文电机模型 |
| 自由-base 关节反作用 | 无法确认臂-机体耦合 | 已做隔离检查：终值 0.020000 rad、base 反向 −0.118°；严格动量守恒未证明 |
| 接触弹簧/阻尼参数 | 无法精确复现 Simscape 接触 | 未实现；当前 MuJoCo 默认软接触 |
| 参考轨迹逐点 | 无法逐点复现 figure-eight | 未实现 |
| EKF/传感器噪声 | 无法复现估计器动态 | 未实现 |
| 官方代码 | 无法核对公式实现 | 只能 `INDEPENDENT_PAPER_REIMPLEMENTATION` |

## 9. 当前判定

- 方法规格：`SPEC_EXTRACTED`。
- 机器人模型：`PAPER_INSPIRED_MODEL_ONLY`，G0 `G0_ADVANCED_PARTIAL`（质量/质心、几何 H/悬停配平、旋翼执行器阶跃/饱和、自由-base 关节反作用、关节 Eq (6)、墙面软接触；论文 CAD 惯量/旋翼系数/接触标定/严格动量守恒仍缺）。
- NMPC：`NOT_IMPLEMENTED`。
- INDI：`NOT_IMPLEMENTED`。
- 接触实验：`NOT_RUN`。
- 不能称 `PAPER_EXPERIMENT_REPRODUCED`，也不能称“欠驱动接触基线已建立”。
