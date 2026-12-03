# R2 Stage 2 最终判定

日期：2026-11-28  
阶段目标：从全驱动 PAC 正例转向欠驱动 CA-NMPC + INDI，获得一个物理可信、至少复现一个完整末端接触任务的成熟基线。  
最终判定：**STAGE2_PARTIAL / 欠驱动接触基线尚未建立**。

## 1. 逐线状态

| 线 | 状态 | 关键证据 |
|---|---|---|
| PAC Example 4 冻结 | `PAC_EXAMPLE4_L2 = PASS`，`PAC_PAPER_L3 = NOT_YET` | Stage 1 run_01/run_02 逐位一致；15,000 物理步 / 1,500 NMPC；接触 5.167 s；平均力 4.044585 N |
| PAC 论文参数自由飞行 | `PARTIAL_PAPER_PARAMETER_RECONSTRUCTION`；`FREE_FLIGHT_TARGET = PASS_IDEAL_STEADY_STATE` | 30,000 样本 / 7,500 NMPC 全 status 0；稳态 `-0.357140559 m` vs 理想 `-0.357142857 m`，误差 `2.30e-6 m` |
| CA-NMPC 方法规格 | `SPEC_EXTRACTED` | 状态 15、输入 5、N=20、dt=0.05、100 Hz NMPC / 500 Hz INDI、Table I 权重、Eq (11) 外力估计、Eq (16)(17) INDI |
| CA-NMPC 模型 | `G0_ADVANCED_PARTIAL` | 总质量 0.828 kg；质心误差 1.11e-16 m；悬停总推力 8.12268 N = 重量；旋翼执行器 `t63=0.051 s`、0–4 N 饱和；自由-base 关节终值 0.020000 rad、base 反向俯仰 −0.118°；关节 Eq (6) 误差 1.79e-4 rad；墙面法向力单调、摩擦方向正确 |
| CA-NMPC G1 | `NOT_RUN` | 无 NMPC/INDI 控制器；有旋翼执行器但未闭环 |
| CA-NMPC G2 | `NOT_RUN` | 有墙面软接触模型；G1 未过 |
| CA-NMPC G3 | `NOT_RUN` | 无完整接触任务 |
| CA-NMPC G4 | `NOT_RUN` | G3 未过 |
| CA-NMPC G5 | `NOT_RUN` | 无公平消融 |
| AM-Planner | `AM_PLANNER_PLANNING_BASELINE_ARCHIVED`，但 `FOUR_STATE_RUN_AUDIT = UNVERIFIED`、`PAPER_SCENE = NOT_REPRODUCED` | 既有文档归档；本轮未重跑 |
| PX4/基础设施 | `NO_CHANGE` | 本阶段未投入 |

## 2. 关键结论

1. **PAC 的成熟度是分层的，不能混写。** 全驱动 Example 4 是一个可信的 L2 基线：确定性重复逐位一致、接触力/旋翼推力/求解器状态都有日志级证据。但 `PAPER_COMPARABILITY = FAIL`，不能称论文复现。论文参数 4 N 自由飞行补上了“稳态位移与理想值 2.3e-6 m 内一致”的强证据，却仍因执行器限幅、末端几何、质心 offset 和 acados/MATMPC 差异只能算 `PARTIAL`。

2. **CA-NMPC 的 G0 已从“质量/质心”推进到执行器与自由-base 反作用，但仍不是完整 G0。** 现在已有几何 `H`、悬停总推力配平（8.12268 N = 重量，线/角加速度近零）、差动推力符号、旋翼一阶执行器（`t63=0.051 s`、拟合 `τ=0.0495 s`）、0–4 N 饱和、倾斜 20° 推力方向、关节 Eq (6) 阶跃响应（最大误差 1.79e-4 rad）、自由-base 关节反作用（终值 0.020000 rad、base 反向 −0.118°、质心漂移 2.7e-9 m）、墙面法向力-穿透单调和摩擦方向。仍缺论文 CAD 惯量、论文旋翼倾角/推力系数/真实电机动态、接触刚度/阻尼标定和严格动量守恒；NMPC/INDI 仍未实现，所以不能开始 G1 控制器调参，更不能把 `G0_ADVANCED_PARTIAL` 写成 `G0_PASS`。

3. **没有出现用增益掩盖模型错误。** PAC 的三次失败分别由物理质量、参考 yaw、QP 正则化引起，均按模型/接口/数值问题修正；CA 在模型未完成时没有启动控制器调参。符合 Stage 2 的止损规则。

4. **论文参数缺口是实质性的，不是形式问题。** PAC 的执行器上下限与末端/质心 offset、CA 的 `H` 矩阵与惯量都没有公开数值；任何“完全按论文参数”的说法都不成立。正确标签已写入源码审计与两份报告。

5. **AM-Planner 只归档，不冒充复现。** 既有 grasp/lift 轨迹发布、Table I 独立重建与连续时间约束审计保留；四状态审计、作者场景、可执行接口仍未完成，保留 `NOT_REPRODUCED`，不阻塞 CA-NMPC。

## 3. 与 Stage 2 验收目标的差距

Stage 2 的第一目标是“至少复现一个完整末端接触任务的欠驱动基线”。当前差距：

- 旋翼已有可运行的合成执行器：一阶 `τ=0.05 s`、0–4 N 硬饱和、site 局部 `+z` 推力；但论文旋翼倾角、推力/力矩系数和真实电机动态仍未获得；
- 悬停推力与配平已在模型级闭合，但不是闭环飞行控制器；
- 关节 Eq (6) 已在固定-base、零重力下验证；自由-base 反作用已补，base 反向俯仰 `−0.118°`、质心漂移 `2.7e-9 m`，但论文 CAD 惯量下未验证，严格动量守恒未证明；
- 墙面软接触的法向力与摩擦方向已检查，但接触刚度/阻尼与摩擦系数未按论文标定；
- 没有 CA-NMPC 的 NMPC 层；
- 没有 whole-body INDI 层；
- 没有 G1/G2/G3 任何一条正向日志。

因此：**`UNDERACTUATED_CONTACT_BASELINE = NOT_ESTABLISHED`**。这不是“结果不好”，而是“还没有开始跑控制器”。

## 4. 仍然成立的可交付基线

| 基线 | 等级 | 用途 |
|---|---|---|
| PAC Example 4 全驱动接触 | `L2_PASS` | 全驱动参考；接触力/阻抗/执行器日志齐全 |
| PAC 论文参数 4 N 自由飞行 | `PARTIAL_PAPER_PARAMETER_RECONSTRUCTION` | 参数对齐参考；稳态位移可核对 |
| CA-NMPC 独立模型 | `PAPER_INSPIRED_MODEL_ONLY`，G0 部分 | 欠驱动模型的起点，不是基线 |
| AM-Planner | `PLANNING_BASELINE_ARCHIVED` | 全身规划/末端参考接口参考，不是接触控制器 |

## 5. 下一步（按 G0→G5 顺序，不得跳关）

1. **G0 剩余补齐**：执行器与自由-base 反作用已有合成基线；仍需补论文 CAD 惯量、论文旋翼倾角/推力系数/真实电机动态、墙面接触刚度/阻尼标定，并把严格动量守恒核清。当前几何 `H`、悬停配平、关节 Eq (6)、执行器阶跃/饱和、自由-base 反作用和摩擦方向已通过。
2. **G0 冻结**：只有上述剩余项通过后，才把 `G0_ADVANCED_PARTIAL` 升级为 `G0_PASS`；不得用控制器增益掩盖剩余模型缺口。
3. **G1**：无接触悬停、位置阶跃、臂运动；确认 NMPC 与 INDI 都在实际运行，执行器合法，动力学不发散。
4. **G2**：按论文参考力建立低力接触（不擅自用 10 N / 15°）；验证法向力、姿态、力估计、臂反作用。
5. **G3**：竖直墙面平面轨迹 + 连续接触力跟踪；统一计算法向力 RMSE、末端 RMSE、姿态 RMSE、执行器越界。
6. **G4**：只有 G3 通过才做摩擦/5 m/s 风扰。
7. **G5**：完整 CA-NMPC-CINDI vs ATT-INDI vs no-INDI vs HIC/SOTA，同模型/估计器/初始条件/参考/接触/预算。

## 6. 交付文件

本阶段已生成：

- `R2_STAGE2_SOURCE_AND_PARAMETER_AUDIT.md`
- `R2_PAC_PAPER_PARAMETER_REPORT.md`
- `R2_PAC_FREE_FLIGHT_COMPARISON.csv`
- `R2_CA_NMPC_FULL_METHOD_SPEC.md`
- `R2_CA_NMPC_MODEL_VALIDATION.md`
- `R2_CA_NMPC_G0_G5_RESULTS.csv`
- `R2_CA_NMPC_ABLATION_REPORT.md`
- `R2_STAGE2_FAILURE_LEDGER.md`
- `R2_STAGE2_FINAL_VERDICT.md`

另保留：

- `pac_paper_params/runs/free_flight_20261128_175233/`（正式 run、日志、metrics、CSV、PNG）
- `ca_nmpc/model/underactuated_arm.xml`、`underactuated_arm_g0.xml`、`underactuated_arm_joint_test.xml`、`underactuated_arm_freebase_joint.xml`、`ca_nmpc/g0_checks.py`、`ca_nmpc/g0_checks_v3.py`、`ca_nmpc/reports/G0_model_validation_v2.json`、`ca_nmpc/reports/G0_model_validation_v3.json`；旧版 `validate_g0.py` 与 `G0_model_validation.json` 保留
- `R2_G0_MODEL_CHECKS.png`（v2 三面板：悬停推力分配、关节 Eq (6) 阶跃、墙面法向力-穿透）；绘图脚本 `ca_nmpc/plot_g0_checks.py`
- `R2_G0_ACTUATOR_FREEBASE.png`（v3 三面板：执行器阶跃、0–4 N 饱和、自由-base 关节反作用）；绘图脚本 `ca_nmpc/plot_g0_actuator_freebase.py`
- 更新后的 `R2_AM_PLANNER_CLOSURE.md`

## 7. 一句话判定

**PAC 全驱动基线已冻结，PAC 论文参数自由飞行达到理想稳态但只能算部分重建；CA-NMPC 的 G0 已补上几何 H、悬停配平、旋翼一阶执行器与 0–4 N 饱和、自由-base 关节反作用、关节 Eq (6) 和墙面接触/摩擦方向，但仍缺论文 CAD 惯量、论文旋翼系数/真实电机动态、接触参数标定与严格动量守恒，尚未建立任何欠驱动接触基线。Stage 2 未完成，下一步先补 G0 剩余模型项，不得直接调 CA-NMPC 力增益。**
