# R2.1 PAC 原生复现报告（Stage 1）

日期：2026-11-28  
对象：Alharbat et al., *Predictive Admittance Control for Aerial Physical Interaction*, IEEE RA-L 2025  
仓库：`SaxionMechatronics/predictive-admittance-control-standalone`  
本地根：`C:\Users\Administrator\Documents\ChatGPT\青苗计划\FixedRotorArm\R2`

## 0. 结论先行

**作者参与维护的开源实现已经在原始全驱动六旋翼 Fiberthex 模型上真实完成一次 15 s 的接触—保持—撤离闭环，并在第二次独立进程中逐位复现。** 两次运行的 15,000 步状态、控制、接触力、导纳状态全部相同；第二次的 1,500 次 NMPC 调用全部返回 acados status 0。

但这**不是论文实验的定量复现**。该仓库是作者维护的“standalone educational implementation”，其质量、惯量、推力系数、预测时域、权重、阻抗参数和求解器均与论文 Table I/II 及 MATLAB-Simulink + MATMPC 实验不同；它的 Example 4 是 MuJoCo 墙面仿真，而论文的墙面结果是 FT45 实机实验。因此：

| 判定 | 结果 |
|---|---|
| `OFFICIAL_AUTHOR_REPO_CODE_RUN` | **PASS** |
| `SOLVER_RETURN` | **PASS**（run_02：1500/1500 status 0） |
| `DYNAMIC_VALIDITY` | **PASS（仅日志级物理一致性）** |
| `TASK_SUCCESS` | **PASS（按仓库 Example 4 定义）** |
| `PAPER_COMPARABILITY` | **FAIL** |
| 正式等级 | **L2；L0 因许可证缺失为条件通过；L3 未达；L4 不授予；L5 未运行** |

一句话：**我们得到了一个合法、可重复的全驱动接触基线，但还没有得到论文的定量复现，更没有欠驱动四旋翼的接触能力证据。**

## 1. 实际运行了什么

入口是仓库默认 Example 4：

```python
example_fiberthex_interaction()
```

原始脚本的 `printf "4\n" | python pac_standalone.py` 在没有显示窗口的 WSL 中会停在 `finally` 等待 viewer 关闭；用 `xdotool` 关闭会触发 `X Error BadDrawable`，进程被 X 杀死。正式运行只把 `mujoco.viewer.launch_passive` 替换为 no-op viewer，控制循环、`mj_step`、模型、参考、日志和视频渲染均保留。第二次运行在此之上只读追加 `self.solver.get_status()`。

| 项 | 值 |
|---|---|
| 仿真步长 | 0.001 s |
| 物理步数 | 15,000 |
| NMPC 控制周期 | 0.01 s（100 Hz） |
| NMPC 调用 | 1,500 |
| 预测离散步长 | 0.1 s |
| 预测步数 | 10（1.0 s） |
| 状态 / 控制 | 28 / 6 |
| 场景 | 全驱动六旋翼 + MuJoCo 刚性墙 |
| 墙位置 | `x=3.0`，半厚 0.05 m，表面 `x=2.95` |
| 末端 | 半径 0.01 m 的球，机体系偏移约 `[0.6019, -0.3475, 0]` |
| 任务 | 5 个零阶保持位置参考，总时长 15 s |
| 求解器 | acados `SQP_RTI` + `PARTIAL_CONDENSING_HPIPM`，`GAUSS_NEWTON` |
| 运行耗时 | 40.30 s，realtime factor 0.37× |

原始参考：

| 时间 | 参考 x |
|---|---|
| 0–2 s | 1.0 m |
| 2–5 s | 2.9 m |
| 5–7 s | 3.4 m |
| 7–10 s | 3.8 m |
| 10–15 s | 2.5 m |

3.4 m 和 3.8 m 是**故意压进墙内**的参考。末端被墙挡住后，位置跟踪误差必然很大；把 Example 4 的大位置 RMSE 当作“控制器失败”是错误的。该任务的验收对象是接触是否真实发生、能否保持、能否撤离，而不是位置参考能否被跟踪。

## 2. 接触—保持—撤离结果

接触判定为末端接触力模长 `> 0.1 N`，与论文的 0.2 N 死区不同；代码没有实现论文死区。

| 指标 | 值 |
|---|---|
| 接触起始 | **5.608 s** |
| 接触释放 | **10.775 s** |
| 接触持续时间 | **5.167 s**（5,167 个采样） |
| 接触段平均力 | **4.0446 N** |
| 接触段 RMS | **4.3581 N** |
| 接触段标准差 | **1.6232 N** |
| 稳态接触均值（8.5–10.0 s） | **5.5669 N** |
| 稳态接触标准差 | **0.0317 N** |
| 峰值 | **12.0187 N @ 5.626 s** |
| 峰值向量 | `[-12.0187, -1.3e-5, 1.77e-4] N` |
| 峰值后稳态 | 约 5.5–5.6 N |
| 释放后最大力（>10.975 s） | **1.23e-5 N** |
| 释放后重新接触采样 | **0** |
| 末端最终位置 | `[2.46345, 4.58e-6, 0.999912] m` |
| 撤离成功 | **true** |

按参考段拆分：

| 段 | 力均值 |
|---|---|
| 接触起始–7 s | 2.661 N |
| 7–10 s | 5.052 N |
| 10–10.775 s（参考已退出，尚未脱离） | 2.632 N |

12.0187 N 是接触起始后 18 ms 的瞬态峰值，不是持续保持力。稳态 5.57 N 与论文墙面实验的约 4–7 N 同量级，但**不是同一台机器人、同一组参数、同一种接触传感**，不能当作论文数值复现。

接触的物理一致性：

| 检查 | 结果 |
|---|---|
| 接触力法向占比 | **99.70%** |
| 切向力占比 | 4.60% |
| 末端球心最小 x（接触段） | 2.93875 m |
| 末端球面与墙面的最大几何侵入 | **0.109 mm** |
| 最大姿态误差（相对参考四元数） | **0.754° @ 6.529 s** |
| 接触段平均姿态误差 | **0.193°** |
| 姿态四元数模长 | 0.999999999999999–1.0 |
| NaN / Inf | 无 |

0.109 mm 是 MuJoCo 软接触的数值侵入，远小于球半径 10 mm。接触力几乎纯法向，末端没有沿墙滑移。

## 3. 执行器、求解器与重复性

| 检查 | 结果 |
|---|---|
| 旋翼推力范围 | 0.6338–9.0105 N |
| 推力上下限 | 0.25344–11.979 N |
| 推力越界 | **0** |
| 控制输入范围 | -20.0000–25.0000 N/s |
| 控制输入上下限 | -20–25 N/s |
| 控制输入越界 | **0** |
| 旋翼推力积分一致性 | 14,999 步 ×6 旋翼，最大误差 **0.0 N** |
| 求解状态 | 1,500 次全部 **0** |
| 求解时间 mean | **0.3199 ms** |
| 求解时间 p95 | **0.402 ms** |
| 求解时间 max | **1.873 ms** |

第二次运行与第一次运行的比较：

| 数组 | 最大绝对差 |
|---|---|
| position | 0.0 |
| quaternion | 0.0 |
| velocity | 0.0 |
| angular velocity | 0.0 |
| rotor forces | 0.0 |
| impedance position | 0.0 |
| impedance velocity | 0.0 |
| contact forces | 0.0 |
| control | 0.0 |
| time | 0.0 |

两次是不同进程、相同配置；第二次额外执行了 1,500 次 `get_status()` 只读调用。轨迹逐位一致，说明在该确定性 MuJoCo/acados 配置下基线可重复。求解墙钟时间不同（0.3225 ms vs 0.3199 ms），这是计时噪声，不影响状态。

**指标修正声明**：第一次后处理把长度为 15,000 的 `solve_times` 全部取平均，其中只有 1,500 个非零，得到 0.032 ms 的错误均值。修订版只对非零求解调用统计，得到 0.320 ms。旧文件保留为各 run 的 `metrics_v1.json`，修订版写入 `metrics.json`；错误本身记入失败账本 FL-11。

## 4. PAC 方法是否真的在运行

代码中逐项核对到的 PAC 组成：

| 组成 | 代码位置 / 证据 |
|---|---|
| 末端平移动力学 | `pac_standalone.py` Eq. 2a 实现，含 `R_B G_f gamma`、`f_c`、`omega_dot × r_ee + omega × (omega × r_ee)` |
| 转动动力学 | Eq. 2b，含 `G_tau gamma`、`r_ee × (R^T f_c)` |
| 推力一阶动态 | `rotor_thrusts_dot = controls` |
| 导纳内部状态 | 状态 19:22 为 `imp_pos`，22:25 为 `imp_vel` |
| 导纳动力学 | `imp_vel_dot = inv(M)(-D imp_vel - K imp_pos + f_c)`，即 Eq. 5 |
| 导纳进入预测 | `imp_pos`/`imp_vel` 是 NMPC 状态的一部分，预测模型同时积分机器人模型与导纳模型 |
| 目标函数 | `p - imp_p - refs`、`pdot - imp_pdot - refs`，即 Eq. 8 的 PAC 形式 |
| 约束 | 推力上下限、推力速率上下限 |
| 接触反馈 | MuJoCo `ft_sensor` 接触力进入状态与导纳 |

因此**方法核心存在，且实际参与了闭环**。这不是“跑了一个普通轨迹跟踪器再贴一个导纳滤波器”。

但需要明确两点：

1. 代码目标函数额外有 `0.1` 的控制输入二次罚，而论文明确说没有显式输入罚、只靠硬约束限制控制量。这是方法实现差异，不只是参数差异。
2. 代码的 19 维权重向量把 `pddot` 和 `omega_dot` 的权重放在零块里，与论文 `Q_ddp=0`、`Q_domega=0` 一致；这部分可对齐。真正不一致的是 `Qp`、`Qdp`、`Qq`、`Qomega`、阻抗参数和输入罚。

## 5. 导纳状态是否真的吸收了被墙阻挡的参考

在 7–10 s，参考为 3.8 m，末端被墙固定在约 2.940 m。稳态导纳位置约为 `[-0.686, 0.001, -0.001] m`，即导纳状态把约 0.686 m 的“压墙深度”吸收掉。

PAC 自身残差定义为：

\[
e_{\mathrm{PAC}} = \| p - \delta - p_r \|_2
\]

| 窗口 | RMS | 最大 |
|---|---|---|
| 全部接触段 | 0.5843 m | — |
| 稳态 8.5–10.0 s | **0.1867 m** | **0.2999 m** |
| 释放段 10–10.775 s | 1.2150 m | — |

稳态残差不是零，说明“导纳进入预测”并没有让机器人完美跟踪理想阻抗；它只是把原本 0.85 m 的不可实现压入量，压缩到约 0.19 m 的残差。这个结果应当如实写成“PAC 部分吸收”，不能写成“精确跟踪理想阻抗”。

## 6. 和论文的五项独立判定

| 判定 | 结果 | 依据 |
|---|---|---|
| `CODE_RUN` | **PASS** | 15,000 步真实前向；1,500 次 NMPC；有状态、控制、接触力、导纳、视频、PKL/CSV |
| `SOLVER_RETURN` | **PASS** | 第二次 1,500/1,500 status 0；无求解失败 |
| `DYNAMIC_VALIDITY` | **PASS（限日志级）** | 推力/控制限幅 0 越界；推力积分误差 0；接触近乎纯法向；几何侵入 0.109 mm；姿态误差 <0.76°；无 NaN |
| `TASK_SUCCESS` | **PASS（仓库场景）** | 接触 5.167 s；释放后力 <1.3e-5 N；无重新接触；末端退到 2.463 m |
| `PAPER_COMPARABILITY` | **FAIL** | 机器人参数、时域、权重、阻抗、求解器、场景均不同；没有论文力参考；没有 SoTA 对照 |

`DYNAMIC_VALIDITY` 的边界必须写清：这里验证的是**日志内部一致性**与执行器/几何约束，不是对论文机器人刚体参数、接触模型或 FT45 传感链的独立辨识。它足以支撑 L2 的“物理/轨迹约束检查”，不足以支撑论文的定量动力学复现。

## 7. 为什么不能叫论文复现

关键差异（完整 33 项见 `pac_official/reports/R2_PAC_CODE_PAPER_DIFF.csv`）：

| 项 | 论文 | 代码 |
|---|---|---|
| 质量 | 2.8 kg | 2.0 kg |
| 惯量 | `[0.115, 0.114, 0.194]` | `[0.0619, 0.4647, 0.4716]` |
| 推力系数 | `11.75e-4 N/Hz²` | `9.9e-4 N/Hz²` |
| 控制频率 | 250 Hz | 100 Hz |
| 预测时域 | 1.5 s / N=15 | 1.0 s / N=10 |
| 位置权重 | 50 | 30 |
| 速度权重 | 50 | 15 |
| 四元数权重 | `5e5` | `1e8` |
| 角速度权重 | 1 | 15 |
| 输入罚 | 无 | 0.1 |
| 阻抗 M/D/K | 2.8 / 11.2 / 11.2 | 1.5 / 10 / 6 |
| 力死区 | 0.2 N | 无 |
| 墙面实验 | FT45 实机 | MuJoCo 接触传感器 |
| 求解器 | MATMPC + qpOASES + RTI | acados + HPIPM + SQP_RTI |

论文的墙面实验在 1–12 s 维持约 4–5 N，12 s 后参考继续压入，力升至约 6–7 N；代码是 5.608–10.775 s，分段均值 2.66 N 与 5.05 N，稳态 5.57 N。两者时间轴、机体、参数、传感都不同。论文的自由飞行 4 N 脉冲仿真也没有在 Example 4 中实现。

仓库 README 自己定位为“simple educational implementation”，且提交晚于论文，不能把它当成论文投稿代码。许可证文件缺失（L0 条件通过），在对外发表或再分发前必须取得作者许可。

## 8. 消融状态

| 配置 | 状态 | 说明 |
|---|---|---|
| A. 作者 PAC 完整实现 | **已运行** | run_02，指标见上 |
| B. 级联导纳 + 轨迹跟踪 NMPC | **NOT_RUN** | 仓库没有该 SoTA 实现；需要按论文 [13] 建独立分支，不能靠降增益冒充 |
| C. 论文其他正式对照 | **NOT_AVAILABLE** | 未见作者提供 SoTA 代码 |
| D. 同参数论文化 PAC | **NOT_RUN** | 需要把质量/惯量/推力/时域/权重/阻抗改成论文值，属于新分支 |

所以 R2.1.4 的消融**没有完成**。当前只能给“作者 Example 4 的 PAC 正例”，不能给“PAC 优于 SoTA”的结论。

## 9. 证据文件

| 文件 | 内容 |
|---|---|
| `pac_official/common_evaluation/pac_runs_metrics.json` | 两次运行的完整指标与配置 |
| `pac_official/common_evaluation/pac_runs_metrics.csv` | 压缩指标行 |
| `pac_official/common_evaluation/pac_run_comparison.json` | 逐位重复性比较 |
| `pac_official/common_evaluation/PAC_EXAMPLE4_CONTACT_EVIDENCE.png` | 位置、接触力、导纳、旋翼推力四联图 |
| `pac_official/common_evaluation/PAC_EXAMPLE4_CONTACT_SNAPSHOT.png` | 8 s 接触帧 |
| `pac_official/original_runs/run_01_example4/` | 第一次运行：日志、PKL、CSV、MP4、PNG、无头包装 |
| `pac_official/original_runs/run_02_example4_status/` | 第二次运行 + 求解状态 |
| `pac_official/reports/R2_PAC_CODE_PAPER_DIFF.csv` | 33 项代码—论文差异 |
| `pac_official/source_audit/` | commit、SHA、子模块、许可证审计 |
| `pac_official/environment/` | WSL、包版本、acados 构建、无头渲染审计 |

复算命令：

```bash
cd /root/r2/r2root/common_evaluation
/root/r2/env/bin/python analyze_pac_runs.py
/root/r2/env/bin/python materialize_run_metrics.py
/root/r2/env/bin/python make_pac_evidence_plot.py
```

## 10. 下一步（按顺序，不跳级）

1. **许可证**：联系作者确认代码使用许可；未确认前不得把代码或派生实现写入论文/公开仓库。
2. **论文化 PAC 分支**：按 Table I/II 建立 `pac_paper_params` 分支，质量 2.8 kg、惯量、推力/阻力系数、250 Hz、N=15/1.5 s、权重、阻抗、0.2 N 死区；先跑论文自由飞行 4 N 脉冲，争取首个 L3 指标。
3. **SoTA 独立分支**：按 [13] 实现级联导纳 + 轨迹跟踪 NMPC，严格同机器人、同初态、同参考、同接触、同传感、同计算预算；不得用降增益代替。
4. **只有在 L3 通过后**，才讨论 PAC 从全驱动六旋翼迁移到欠驱动 FRA 四旋翼。当前禁止把六旋翼的 15° 接触能力直接写成四旋翼能力。
5. CA-NMPC + INDI 保持第二优先级，等 PAC 原始证据锁死后再开，避免两条线同时停在 NOT_IMPLEMENTED。

当前不应做的事：继续调 Example 4 的参考深度去凑论文力曲线；把峰值 12 N 当作“达到 10 N 任务”；把 headless shim 说成方法修改；把两次相同配置的重复说成鲁棒性验证。
