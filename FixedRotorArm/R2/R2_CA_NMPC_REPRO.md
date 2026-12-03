# R2.2 CA-NMPC + INDI 复现报告（模型阶段）

日期：2026-11-28  
状态：**G0_ADVANCED_PARTIAL / G1–G5 NOT_RUN**

## 1. 事实

- 已识别论文：Darwin Liu、Tamas Keviczky、Sihao Sun，*Contact-Aware Incremental Model Predictive Control for an Underactuated Aerial Manipulator*，arXiv:2609.11661，2026-09-10，8 页。
- 已确认平台：欠驱动四旋翼 + 刚性单连杆 1-DoF 机械臂；基座 0.808 kg，臂 0.02 kg、0.205 m，总 0.828 kg。
- 已确认任务族：垂直/倾斜墙面 figure-eight、多参考法向力、摩擦、5 m/s 风扰动。
- 已确认控制结构：100 Hz 接触感知 NMPC（N=20，dt=0.05）+ 500 Hz whole-body INDI。
- 已确认状态 15 维、输入 5 维；Table I 权重、Eq (11) 外力估计、Eq (16)(17) INDI 已提取。
- **未获得**：官方代码、补充材料、代码许可证、论文旋翼 `H` 矩阵、基座/臂 CAD 惯量、旋翼倾角/推力系数、电机饱和/动态、接触弹簧/阻尼具体值、参考轨迹逐点。
- **已做**：独立 MuJoCo 模型（3 body、nq=8、nv=7）；G0 质量/质心/自由落体；几何 `H` 与悬停配平；差动推力符号；关节 Eq (6) 隔离测试；墙面软接触法向力/摩擦方向；4 个旋翼 `general` 执行器的一阶动态与 0–4 N 饱和；自由-base 关节反作用。
- **未做**：NMPC、INDI、G1–G5；论文旋翼倾角/推力系数/真实电机动态、论文 CAD 惯量、接触弹簧-阻尼标定仍未获得。

## 2. 五判定

| 判定 | 结果 | 说明 |
|---|---|---|
| `CODE_RUN` | **PARTIAL** | MuJoCo XML 加载 + G0 脚本真实运行；无控制器 |
| `SOLVER_RETURN` | **NOT_RUN** | 没有 NMPC/INDI 求解器调用 |
| `DYNAMIC_VALIDITY` | **PARTIAL** | 质量/质心/自由落体、悬停推力、旋翼一阶执行器与 0–4 N 饱和、关节 Eq (6)、自由-base 关节反作用、接触法向/摩擦方向通过；执行器参数为合成基线，严格动量守恒未证明，论文 CAD/接触标定缺失 |
| `TASK_SUCCESS` | **NOT_RUN** | 没有接触任务 |
| `PAPER_COMPARABILITY` | **NOT_ASSESSED** | 无官方代码、无 `H`、无完整模型 |

## 3. 等级

| 级别 | 状态 |
|---|---|
| L0 `SOURCE_VERIFIED` | **部分**：论文/正式版/README 已核，代码/LICENSE 未获得 |
| L1 `ORIGINAL_EXECUTION_PASS` | **未达**：无官方代码 |
| L2 `PHYSICAL_OR_PLANNING_VALIDATION_PASS` | **未达**：`G0_ADVANCED_PARTIAL`，无 G1–G5 |
| L3 `PAPER_METRIC_REPRODUCED` | **未达** |
| L4 `REPEATED_BASELINE_ESTABLISHED` | **未达** |
| L5 `CROSS_PLATFORM_TRANSFER_PASS` | **未达** |

**不能把“没有开始”写成“方法失败”或“不可复现”。** 当前对 CA-NMPC 的唯一结论是：资料不足，尚未建立任何基线。

## 4. 下一步（按 R2.2 顺序）

1. 正式检索论文页、arXiv、作者主页、GitHub、补充材料；确认正式版与预印本差异。
2. 若无官方代码，列出缺失参数清单，联系作者；同时准备 `PAPER_INSPIRED_INDEPENDENT_REIMPLEMENTATION`。
3. 在独立 MuJoCo 模型中继续补论文 CAD 惯量、论文旋翼倾角/推力系数/真实电机动态、接触弹簧-阻尼标定，并核清严格动量守恒；旋翼一阶执行器与 0–4 N 饱和、自由-base 关节反作用已有合成基线，几何 H、悬停配平、关节 Eq (6)、墙面法向/摩擦方向已通过。
4. 跑 G1：无接触悬停与末端轨迹跟踪；先不做接触。
5. G2：静态低力接触；G3：连续轨迹 + 法向力；G4：风/摩擦；G5：对照消融。
6. 每关记录力、位置、姿态、执行器、接触、求解状态；缺参数时明确标 `PAPER_INSPIRED`。

## 5. 禁止项

- 不得用 FRA 三关节臂直接替代论文单关节臂做“原始复现”。
- 不得把 figure-eight 写字任务写成“持续 8 N 接触”；按论文实际力设定。
- 不得加入自创力控制补丁来掩盖论文方法失败；数值修复必须标 `BASELINE_IMPLEMENTATION_FIX`。
- 不得在无官方代码时使用 `OFFICIAL_CODE_RUN` 或 `PAPER_EXPERIMENT_REPRODUCED`。

## 6. 交付状态

当前有方法规格 `R2_CA_NMPC_METHOD_SPEC.md`、完整重建规格 `R2_CA_NMPC_FULL_METHOD_SPEC.md`、模型验证 `R2_CA_NMPC_MODEL_VALIDATION.md`、G0–G5 表 `R2_CA_NMPC_G0_G5_RESULTS.csv`、v2 三面板图 `R2_G0_MODEL_CHECKS.png`、v3 三面板图 `R2_G0_ACTUATOR_FREEBASE.png`。G1–G5 未运行，不预填任何论文结果。
