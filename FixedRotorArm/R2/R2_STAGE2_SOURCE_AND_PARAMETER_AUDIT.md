# R2 Stage 2 源码与参数审计

日期：2026-11-28  
范围：PAC 论文参数分支、CA-NMPC 论文参数与独立模型、AM-Planner 归档边界  
原则：只记录能从论文、作者源码或本次实际运行日志核对的内容；论文未给出的值标 `UNSPECIFIED`，派生值标 `DERIVED`，自行假设标 `ASSUMED_FOR_REIMPLEMENTATION`。

## 1. 版本与源码身份

### 1.1 PAC

| 项 | 值 | 证据 |
|---|---|---|
| 仓库 | `SaxionMechatronics/predictive-admittance-control-standalone` | GitHub |
| commit | `0794c77f0799fb21c70391e8d89a868598b4495b` | `git rev-parse HEAD` |
| `pac_standalone.py` SHA-256 | `d2becf4cbc8ced7913b89fc4d65fdd6cbf3e83c4e051e71dffed1ee7b0e4faa3` | 79,304 bytes，本次复算 |
| 主项目许可证 | 未发现 `LICENSE` / `COPYING` / `NOTICE` | 仓库根目录 |
| 本阶段新增脚本 | `pac_paper_params/run_paper_free_flight.py` SHA-256 `8fa83c937d425f4c2ac0910f7b906a577fdc876f1e4e9b4a7ebafefa3e03ea5c` | 10,328 bytes |
| 本阶段分析脚本 | `pac_paper_params/analyze_paper_free_flight.py` SHA-256 `3231ea90b511bf7b2befc356bfc9a81a16bdfdd6c467b2a37a59bce342ffba72` | 8,726 bytes |
| 正式运行日志 | `pac_paper_params/runs/free_flight_20261128_175233/logs/PAC_PAPER_FREE_FLIGHT_20261128_175233.pkl` SHA-256 `01d6a223573b355e9680a285c51ea63faac27710e94431487c94b4e181e6637b` | 44,617,738 bytes |
| 论文 PDF | `https://ayhamalharbat.github.io/publication/2025-4-ral/2025-4-RAL.pdf` | 2026-11-28 读取 |

PAC 作者代码未修改。论文参数分支使用作者类的子类与独立运行目录，原始 `pac_official/source/pac_standalone.py` 的哈希与 Stage 1 完全一致。

### 1.2 CA-NMPC

| 项 | 值 | 证据 |
|---|---|---|
| 论文 | Liu, Keviczky, Sun, “Contact-Aware Incremental Model Predictive Control for an Underactuated Aerial Manipulator”, arXiv:2609.11661v1, 2026-09-10, 8 pages | `https://arxiv.org/abs/2609.11661` |
| DOI | `10.48550/arXiv.2609.11661` | arXiv |
| 期刊版本 | IEEE RA-L, vol. 11, no. 12, 2026, DOI `10.1109/LRA.2026.3748692` | TU Delft Repository |
| 许可证 | arXiv 页面标注 CC BY-NC-ND 4.0（论文文本），不代表代码许可 | arXiv |
| 官方代码 | **未找到公开仓库**；arXiv 页面、作者主页、TU Delft Repository 均未给出代码链接 | 2026-11-28 检索 |
| 本阶段实现分类 | `INDEPENDENT_PAPER_REIMPLEMENTATION`，当前为 `PAPER_INSPIRED_MODEL_ONLY` + `G0_ADVANCED_PARTIAL` | 本报告 |
| 主模型 | `ca_nmpc/model/underactuated_arm.xml` SHA-256 `94457352cc2c137ef3107e49c710f024908dd06bd1af156dbf2729d36514481c` | 1,085 bytes |
| G0 接触/执行器模型 | `ca_nmpc/model/underactuated_arm_g0.xml` SHA-256 `a648e0d165044984f3a5cc455d699fe18ac4daa08b72fcd182e8f70f33ed8877` | 2,378 bytes；含关节 motor、4 个旋翼 `general` 执行器、墙面、末端球 |
| 关节隔离模型 | `ca_nmpc/model/underactuated_arm_joint_test.xml` SHA-256 `75e6c907fa5a0a554d7b5c69d7923dd2600c7fc63bcedc48ea4eb3c2aa6c81bd` | 1,261 bytes；weld base，零重力 |
| 自由-base 关节模型 | `ca_nmpc/model/underactuated_arm_freebase_joint.xml` SHA-256 `8db237c4d19e36ea666cc7ab12efe1e936f9b9215d16622b7b0aab97cb5bd55b` | 1,032 bytes；freejoint、零重力、无墙面/旋翼 |
| G0 检查脚本 v2 | `ca_nmpc/g0_checks.py` SHA-256 `c37926de3614e93a1a5a9859d975e27d5a896faf31a6720e5cb9c213520a3a1d` | 15,066 bytes |
| G0 检查脚本 v3 | `ca_nmpc/g0_checks_v3.py` SHA-256 `9d6f689e57a8ab0faf0b8d04a8e8e416a58fb28def1593a88c7d7f5b2227ef68` | 16,218 bytes；执行器 + 自由-base |
| G0 结果 v2 | `ca_nmpc/reports/G0_model_validation_v2.json` SHA-256 `2d75b5f333c5a044d9fec7e99ad75da690138ecdc866943a76fcdf0b700f2a52` | 54,699 bytes；旧 `G0_model_validation.json` 保留 |
| G0 结果 v3 | `ca_nmpc/reports/G0_model_validation_v3.json` SHA-256 `61d091c5e3a8ad60f3f71b9412c9ee5e848ab5a3469bbdbe6de383176f0ab1fb` | 159,836 bytes |
| G0 图 v2 | `R2_G0_MODEL_CHECKS.png` SHA-256 `240060b49079e02f545aa4b3fcbbc9aa6c30d02c49fdf686da21fcf2c440ab74` | 163,860 bytes；三面板 |
| G0 图 v3 | `R2_G0_ACTUATOR_FREEBASE.png` SHA-256 `aa814d81c73a61b9bb50d044f8454af8f5435917982451ae65cbfc6a41a18d5d` | 307,843 bytes；三面板 |
| 执行器探针 | `ca_nmpc/probe_rotor_actuator.py` SHA-256 `2f8408e93521e9544131df70a571bed827e78186d6e93cd0cc945df2adadabb5` | 993 bytes；验证 `general` 执行器力/力矩 |
| cvel 探针 | `ca_nmpc/probe_cvel.py` SHA-256 `ff62c3658f69d91ba18037e0fcb00bdfa7c9c711e4834a2deced2dcbf5ac9052` | 580 bytes；确认 `cvel` 参考点为 body COM |
| 自由-base 探针 | `ca_nmpc/probe_freebase.py` SHA-256 `d2afc848413ea40821838758dca1d3b1e5ae4aa0fa8817fba6c0058338d4d68b` | 1,789 bytes；复算 COM/动量 |
| v3 绘图脚本 | `ca_nmpc/plot_g0_actuator_freebase.py` SHA-256 `4cc39a000608fbe7dce3ee8cfc39b29f92fbeb0a6ba22f0e2d929d446d52f4f1` | 2,994 bytes |

没有官方代码意味着：CA-NMPC 的方程、状态定义、控制分配、接触模型、执行器模型只能从论文正文重建。任何未在论文给出的数值都不得称为作者参数。

## 2. PAC 论文参数清单

| 参数 | 论文值 / 代码值 | 状态 | 说明 |
|---|---|---|---|
| 质量 | 2.8 kg | `EXPLICIT_IN_PAPER` | 本次同时设置 MuJoCo body mass，不只改控制器 |
| 惯量 | `[0.115, 0.114, 0.194] kg m²` | `EXPLICIT_IN_PAPER` | 同时设置 MuJoCo `body_inertia` |
| 推力系数 | `c_t = 11.75e-4 N/Hz²` | `EXPLICIT_IN_PAPER` | 作者代码字段名为 `c_f` |
| 阻力矩系数 | `c_d = 2.388e-5 Nm/Hz²` | `EXPLICIT_IN_PAPER` | 作者代码字段名为 `c_t` |
| 旋翼倾角 | `±20°` | `EXPLICIT_IN_PAPER` | 代码 `alpha_tilt=20` |
| 旋翼间距 | 0.7 m | `EXPLICIT_IN_PAPER` | 代码 `arm_length=0.35`，`DERIVED` |
| 控制频率 | 250 Hz | `EXPLICIT_IN_PAPER` | `dt_control=0.004 s` |
| NMPC 时域 | 1.5 s，N=15，dt=0.1 s | `EXPLICIT_IN_PAPER` | 代码 `horizon=15`，`dt=0.1` |
| 位置权重 | `Qp=50 I3` | `EXPLICIT_IN_PAPER` | 代码 `position_weight=50` |
| 速度权重 | `Qdp=50 I3` | `EXPLICIT_IN_PAPER` | 代码 `velocity_weight=50` |
| 加速度权重 | `Qddp=0` | `EXPLICIT_IN_PAPER` | 代码零权重项 |
| 姿态权重 | `Qq=5e5 I3` | `EXPLICIT_IN_PAPER` | 代码标量 `quaternion_weight=5e5` |
| 角速度权重 | `Qω=1 I3` | `EXPLICIT_IN_PAPER` | 代码 `angular_velocity_weight=1` |
| 角加速度权重 | `Qdω=0` | `EXPLICIT_IN_PAPER` | 代码零权重项 |
| 输入罚 | 论文目标函数无显式输入罚 | `EXPLICIT_IN_PAPER` | 本次用 `control_weight=1e-4` 作为 `NUMERICAL_REGULARIZATION` |
| 阻抗 M | `2.8 I3` | `EXPLICIT_IN_PAPER` | 代码 `M=2.8I` |
| 阻抗 D | `11.2 I3` | `EXPLICIT_IN_PAPER` | 代码 `D=11.2I` |
| 阻抗 K | `11.2 I3` | `EXPLICIT_IN_PAPER` | 代码 `K=11.2I` |
| 力死区 | 0.2 N | `EXPLICIT_IN_PAPER` | 在作者 10 Hz Butterworth 之后逐轴施加 |
| 外力脉冲 | 4 N 沿 `-x_W`，5 s 施加，20 s 移除，30 s 总时长 | `EXPLICIT_IN_PAPER` | Fig. 4 / Section IV-B |
| 执行器推力上下限 | 论文正文与 Table I 未给具体值 | `UNSPECIFIED` | 本次沿用作者代码 `w_min=16`、`w_max=110`，对应 0.25344–11.979 N |
| 推力速率上下限 | 论文 Fig. 6 可见约 ±20 N/s；正文未给数值表 | `DERIVED_FROM_FIGURE` | 本次用 `df_min=-20`、`df_max=20` |
| 末端 offset | 论文未给工具/末端几何 | `UNSPECIFIED` | 本次沿用作者代码 `[0.6019, -0.3475, 0] m` |
| 质心 offset | 论文未给 | `UNSPECIFIED` | 本次用 0 |
| 求解器 | 论文用 MATMPC / MATLAB-Simscape；作者 standalone 用 acados | `IMPLEMENTATION_DIFFERENCE` | 不以绝对毫秒耗时做论文匹配 |

结论：`pac_paper_params` 是 **PARTIAL_PAPER_PARAMETER_RECONSTRUCTION**，不是作者的 MATLAB 仿真逐点复现。论文 Fig. 4 只给曲线，没有逐点数组，因此不能伪造“论文原始数组”做逐点拟合。

## 3. CA-NMPC 论文参数清单

### 3.1 明确给出

| 参数 | 值 | 状态 |
|---|---|---|
| 四旋翼基座质量 | 0.808 kg | `EXPLICIT_IN_PAPER` |
| 机械臂连杆 + 末端质量 | 0.02 kg | `EXPLICIT_IN_PAPER` |
| 机械臂长度 | 0.205 m | `EXPLICIT_IN_PAPER` |
| 总质量 | 0.828 kg | `DERIVED_FROM_PAPER` |
| 关节 | 单自由度 hinge，绕 `y_B`，范围 `[-2π/3, 2π/3]` | `EXPLICIT_IN_PAPER` |
| NMPC 频率 | 100 Hz | `EXPLICIT_IN_PAPER` |
| INDI 频率 | 500 Hz | `EXPLICIT_IN_PAPER` |
| NMPC 时域 | N=20，dt=0.05 s | `EXPLICIT_IN_PAPER` |
| 末端位置权重 | `Qp,E=200 I3` | `EXPLICIT_IN_PAPER` (Table I) |
| 末端指向权重 | `Qn,E=200 I3` | `EXPLICIT_IN_PAPER` |
| 基座位置权重 | `diag([0.2,0.2,0.5])` | `EXPLICIT_IN_PAPER` |
| 基座姿态权重 | `diag([0.5,0.5,100])` | `EXPLICIT_IN_PAPER` |
| 基座速度 / 角速度 | `I3`, `I3` | `EXPLICIT_IN_PAPER` |
| 关节角 / 关节速度 | `1e-3`, `0.1` | `EXPLICIT_IN_PAPER` |
| 力跟踪权重 | `Qf=2.0` | `EXPLICIT_IN_PAPER` |
| 输入权重 | `diag([0.6,0.6,0.6,0.6,1])` | `EXPLICIT_IN_PAPER` |
| 关节位置环增益 | `kp,arm=400`, `kd,arm=30` | `EXPLICIT_IN_PAPER` |
| 虚拟接触刚度 | `kp,c=2.0` | `EXPLICIT_IN_PAPER` |
| 接触过渡宽度 | `wt=2 cm` | `EXPLICIT_IN_PAPER` |
| 倾斜优先姿态增益 | `kq,red=120`, `kq,yaw=80` | `EXPLICIT_IN_PAPER` [24] |
| 角速度环增益 | `KΩ=diag([25,25,20])` | `EXPLICIT_IN_PAPER` [24] |
| 位置 INDI 滤波 | 二阶低通，3 Hz | `EXPLICIT_IN_PAPER` |
| 姿态 INDI 滤波 | 二阶低通，6 Hz | `EXPLICIT_IN_PAPER` |
| 参考力 | 1 N（figure-eight），另测 0.2/0.5/1 N | `EXPLICIT_IN_PAPER` |
| 墙面 | 垂直 / 45° 倾斜白板；黑板粉笔 | `EXPLICIT_IN_PAPER` |
| 风扰 | 约 5 m/s 侧风 | `EXPLICIT_IN_PAPER` |
| 仿真接触 | 弹簧-阻尼，平滑接触；平滑 Coulomb 摩擦；墙面刚度比 `kp,c` 高六个数量级 | `EXPLICIT_IN_PAPER` |

### 3.2 未给出 / 必须自行重建

| 参数 | 状态 | 本次处理 |
|---|---|---|
| 基座惯量张量 | `UNSPECIFIED` | 用 0.2×0.2×0.08 m、0.808 kg 长方体解析惯量 `[0.00312,0.00312,0.00539]`，`ASSUMED_FOR_REIMPLEMENTATION` |
| 旋翼几何、倾角、力/力矩系数 | `UNSPECIFIED` | 四个 rotor site 在 `(±0.35, ±0.35, 0)`；无倾角/推力系数；`ASSUMED_FOR_REIMPLEMENTATION` |
| 控制分配矩阵 `H` | 论文引用 [21]，未列数值 | 只有 `H_GEOMETRY_ONLY`：`Fz=[1,1,1,1]`、`τx=[0.35,0.35,-0.35,-0.35]`、`τy=[-0.35,0.35,0.35,-0.35]`、`τz=0` |
| 电机饱和与动态 | `UNSPECIFIED` | 已加 `general` 执行器：一阶 `τ=0.05 s`、`0–4 N`；`ASSUMED_FOR_REIMPLEMENTATION`，不是论文值 |
| 机械臂根部 offset、连杆惯量 | `UNSPECIFIED` | 根部 0.05 m、细杆惯量 `[8e-7,7e-5,7e-5]`，`ASSUMED` |
| 接触弹簧/阻尼具体参数 | 只给数量级关系 | 当前用 MuJoCo 默认软接触，`MUJOCO_DEFAULT`，不是论文参数 |
| 参考轨迹逐点 | 论文只给 figure-eight 形状与时间轴 | `NOT_REPRODUCED` |
| 执行器指令到推力映射 | 论文给 `H(ωp∘ωp)`，H 未给 | `general` 执行器直接接受 0–4 N 推力；没有 `ω²` 映射、桨叶阻力矩或扭矩-转速曲线 |
| 状态估计/EKF 细节 | 论文给结构，未给噪声/协方差 | `NOT_IMPLEMENTED` |

因此，当前 CA-NMPC 只能标 `PAPER_INSPIRED_MODEL_ONLY`，不能标 `PAPER_EXPERIMENT_REPRODUCED`；G0 只到 `G0_ADVANCED_PARTIAL`，不能升级为 G1 控制器通过。

## 4. AM-Planner 归档边界

现有 `R2_AM_PLANNER_CLOSURE.md` 保留既往 Ubuntu 20.04 / ROS Noetic、作者代码构建、grasp/lift 轨迹发布、write/pull 终止诊断、Table I 独立重建和连续时间约束审计。本阶段未重新运行 AM-Planner，因此：

- `AM_PLANNER_PLANNING_BASELINE_ARCHIVED`：仅表示既往规划结果与接口说明被归档；
- `FOUR_STATE_RUN_AUDIT = UNVERIFIED`；
- `TABLE_I = INDEPENDENT_RECONSTRUCTION_ONLY`；
- `PAPER_SCENE_REPRODUCED = NOT_REPRODUCED`；
- 不阻塞 CA-NMPC。

## 5. 审计结论

1. PAC 论文参数分支的源码身份可核对，运行可复现，参数缺口已显式标记。
2. CA-NMPC 没有公开代码，论文参数只能部分重建；当前完成独立几何模型、几何 `H`/悬停配平、旋翼一阶执行器与 0–4 N 饱和、自由-base 关节反作用、关节 Eq (6)、墙面软接触法向/摩擦方向，G0 为 `G0_ADVANCED_PARTIAL`。
3. 任何把 PAC 的 4 N 自由飞行结果写成“PAC 论文完整复现”的说法都不成立；正确标签是 `PARTIAL_PAPER_PARAMETER_RECONSTRUCTION`。
4. 任何把 CA-NMPC 的 G0 模型检查写成“欠驱动接触基线已建立”的说法都不成立；正确标签是 `G0_ADVANCED_PARTIAL`。
