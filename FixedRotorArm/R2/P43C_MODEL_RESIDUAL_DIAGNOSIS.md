# P43-C 模型横向残差诊断

**日期：** 2026-11-30  
**范围：** 冻结 `u0`、`eta=-90°`、无墙/无接触、50 ms；`underactuated_arm_stage4_nowall.xml`。  
**结论性质：** 参考点错配已排除；横向残差来自**首区间力向量/执行器瞬态**，不是 `subtree_com` 参考点。实际逐旋翼力 + 实测 `qacc[6]` 的同状态瞬时动力学已闭合（`P43_C_MEASURED_INPUT_INSTANT_DYNAMICS = PASS`）；关节接口 bug 真实，但其横向贡献可忽略。

## 1. 先确认：参考点不是原因

显式审计（`P43C_REFERENCE_AUDIT.json`）：

\[
qpos[0:3] = xpos[base] = [4.93388\times10^{-6},\ -3.09434\times10^{-6},\ 1.00048096]
\]

\[
qpos - xpos[base] = [0,0,0]
\]

`qpos` 是基座 body frame origin；`subtree_com` 在 `[1.2081\times10^{-3}, 3.8919\times10^{-6}, 1.00295661]`。`qpos_to_state()` 取 `qpos/qvel`，不是质心。  
因此：

- `P43_C_STATE_REFERENCE = BASE_ORIGIN_CONFIRMED`
- `P43_C_EXPLICIT_COM_ACCELERATION_IN_NMPC = REJECTED`
- `BASE_COM_STATE_MISMATCH = REJECTED`
- C4 不触发。

## 2. 同状态对照：公式和矩阵不是主因

在 C1 的每个 1 ms 实际状态上，用**实际四旋翼力** `f_actual`、实际 `M6/b6/m13` 计算：

\[
a = M_6^{-1}(gen_6 - b_6 - m_{13}\eta_{dd})
\]

与 MuJoCo `qacc[0:6]` 对照（窗口 0–50 ms，51 点）：

| 量 | \(a_y\) 均值 |
|---|---:|
| MuJoCo `qacc_y` | \(-6.13998\times10^{-4}\) |
| 同状态 + 实际矩阵 + 实际力 | \(-5.32643\times10^{-5}\) |
| 同状态 + 冻结矩阵 + 实际力 | \(-4.28212\times10^{-5}\) |

50 ms 末：

| 量 | \(a_y\) |
|---|---:|
| MuJoCo `qacc_y` | \(+1.47095\times10^{-2}\) |
| 同状态 + 实际矩阵 + 实际力 | \(+1.63271\times10^{-2}\) |
| 同状态 + 冻结矩阵 + 实际力 | \(+1.63692\times10^{-2}\) |

同状态残差均值约 \(-5.6\times10^{-4}\)，末时刻约 \(-1.6\times10^{-3}\)；与 `+5.4e-3` 相比小一个数量级，且同状态预测与实际同号。  
**说明：** `M6/b6/m13` 冻结和 `acc6` 公式不是造成 `+5.4e-3` 的主要原因。

## 3. 真正差异：NMPC 用常数 `f_eff`，实际力向量在爬升并出现差动

NMPC 首区间使用：

\[
f_{eff} = f_h + \alpha (u_0 - f_h)
\]

\[
f_{eff} = [2.15505,\ 2.11153,\ 2.15503,\ 2.14112]\ \mathrm N,\quad \sum=8.56273\ \mathrm N
\]

实际 MuJoCo 四旋翼力（C1 同相位）在 50 ms 为：

\[
f_{actual}=[2.23817,\ 2.17375,\ 2.24806,\ 2.21438]\ \mathrm N,\quad \sum=8.87436\ \mathrm N
\]

首帧 `f_actual` 和只有 `8.12268 N`，50 ms 才到 `8.87436 N`。  
不仅总量在爬升，**左右差动也在爬升**：

\[
(f_0+f_2)-(f_1+f_3):\quad 0\ \mathrm N \rightarrow +0.0981\ \mathrm N
\]

这产生实际的滚转力矩爬升，而 NMPC 的 `f_eff` 是常数向量，只匹配了总推力的首区间平均值，没有匹配差动/力矩的时间形状。

## 4. 闭合测试：实际逐旋翼力 + 实测 qacc[6]

原 C1 CSV 的 `d.qacc` 是在 `mj_step` 之后采的，和同一行状态差一拍；直接用会留下 `5.6e-4` 级假残差。P43-M 重跑同一 C1 控制器，但在每个采样状态先 `mj_forward`，使 `state / f_i / qacc[6] / qacc[0:6]` 同一时间戳；状态轨迹与 C1 逐点一致，最大差 `4.36e-17`。只改采样，不改控制器。

P43-M 结果（0–49 ms，50 点）：

| 回放 | \(a_y\) 均值 | 50 ms 末 \(v_y\) |
|---|---:|---:|
| NMPC `a_mpc`（首区间） | \(+5.41469\times10^{-3}\) | \(+2.70734\times10^{-4}\) |
| NMPC 模型 + 常数 `f_eff` | \(+4.62862\times10^{-3}\) | \(+2.31431\times10^{-4}\) |
| NMPC 模型 + 实际逐旋翼力，`eta_dd=0` | \(-1.11329\times10^{-3}\) | \(-5.56647\times10^{-5}\) |
| 实际逐旋翼力 + 实测 `qacc[6]`，同状态瞬时 | \(-2.96452\times10^{-4}\) | 按该均值线性积分 \(-1.48226\times10^{-5}\) |
| 同一输入沿模型 Euler 轨迹回放 | \(-8.49856\times10^{-4}\) | \(-4.24928\times10^{-5}\) |
| MuJoCo 实际基座 | \(-3.07528\times10^{-4}\) | \(-1.53764\times10^{-5}\) |

残差：

- 逐点、冻结 `M6/b6/m13`：均值 \(-1.1076\times10^{-5}\)，最大绝对值 \(4.2121\times10^{-5}\)；
- 逐点、实际矩阵 / 实际 `qfrc_actuator`：最大绝对值 \(5.66\times10^{-16}\) / \(6.94\times10^{-18}\)；
- 同状态瞬时模型积分：\(-1.48226\times10^{-5}\)，实际末速度 \(-1.53764\times10^{-5}\)，差 \(5.54\times10^{-7}\)；
- Euler 回放末速度：\(-4.24928\times10^{-5}\) 对实际 \(-1.53764\times10^{-5}\)，差 \(-2.7116\times10^{-5}\)。

因此：

- `P43_C_MEASURED_INPUT_INSTANT_DYNAMICS = PASS`：同状态方程一致；
- `P43_C_VELOCITY_INTEGRAL_CLOSURE = PASS_ACTUAL_TRACE`：实际 `qacc_y` 积分与末速度误差 `3.4e-21`；
- `P43_M_REPLAY_VELOCITY_CERTIFICATE = PARTIAL_TRAJECTORY_DIVERGENCE`：末速度差 `<1e-4`，但不能用同状态逐点残差的上界解释；
- `P43_C_LATERAL_CAUSE = FIRST_INTERVAL_FORCE_TRANSIENT_CONFIRMED`；关节接口是 `BUG_CONFIRMED`，但其横向贡献仅 `10^{-6}` 量级，`P43_C_JOINT_ACCEL_LATERAL_CONTRIBUTION = NEGLIGIBLE`；
- `P43_C_LATERAL_PREDICTION = FORCE_TRANSIENT_CLOSED_NMPC_UNFIXED`：NMPC 仍用常数 `f_eff` 和 PD `eta_dd`，未用实测输入；
- `BASE_COM_STATE_MISMATCH = REJECTED` 不变；
- `P43_C_CORRECTED_50MS = NOT_TRIGGERED` 不变；只修了关节调用方，未改 NMPC 代码或权重；
- `P43_D = NOT_RUN`；`G1_B/G1_C/G1_D = FAIL_NOT_RERUN`；`G2 = NOT_RUN`。

另一个独立接口发现：`stage42_audit.inverse_arm_tau` 的 `eta_des` 在方程中乘 `M[0:6,6]`、`M[6,6]`，语义是关节角加速度 `eta_dd`；C1 却传入参考角 `ETA=-90°`。P43-N 的数值验证显示，传入 `-1.5708` 时 `qacc[6]` 精确等于 `-1.5708`，传入 `0.0` 时等于 `0.0`，故该问题定性为 `P43_C_ARM_TAU_INTERFACE = BUG_CONFIRMED`。P43-NR 修正后复跑显示，固定 -90° 与完整五维 u0 的基座末速度只差 `3.47e-7 m/s`，相对旧轨迹差 `6.91e-8 m/s`；因此该 bug 的横向贡献可忽略，不能用来解释 `5e-4` 级差异。

## 5. 下一步

关节接口修正与双 50 ms 复跑已完成（P43-NR）。下一步仍不动控制逻辑：

1. 用修正后的真实 `f_i(t)`、`qacc[6](t)` 重新核对 NMPC 首区间 `f_eff` 的力向量/执行器瞬态；
2. 只有 NMPC 自主预测（不允许未来 `f_actual`/`qacc[6]`）通过，才能把 `NMPC_BASE_LATERAL_DYNAMICS` 升级；
3. 在此之前不升级 G1-B、不启动 G2。

NMPC 权重、执行器模型和关节指令仍不修改。

## 6. 产物

- `P43C_REFERENCE_AUDIT.md` / `.json` — 参考点审计；
- `P43C_MODEL_RESIDUAL_DIAGNOSIS.md` — 本文件；
- `P43K_FORCE_ETA_REPLAY.csv` / `.json` — 未对齐 qacc 的 1 ms 回放（保留为反例）；
- `P43L_EXACT_WRENCH_AUDIT.csv` / `.json` — 同状态 exact wrench 审计；
- `P43M_CLEAN_FORCE_ETA_REPLAY.csv` / `.json` — 对齐采样后的闭合测试，主证据；
- `P43N_ARM_TAU_SEMANTICS.md` / `.json`、`stage43_n_arm_tau_semantics.py` — `eta_des` 语义定性与数值验证；
- `P43NR_ARM_INTERFACE_AND_INTEGRAL_AUDIT.md` / `P43NR_SUMMARY.json`、`P43NR_joint_fixed_eta_50MS.csv`、`P43NR_full_u0_50MS.csv`、`stage43_nr_arm_interface.py` — 修正后双 50 ms 复跑与速度积分审计；
- `P43I_SAME_STATE_MATRIX.csv` / `.json`、`P43G_NMPC_MODEL_OPENLOOP.csv` / `.json`、`P43J_ACTUAL_FORCE_REPLAY.csv` / `.json`、`P43E_NMPC_BASE_TRACE.csv` / `.json` — 前序诊断。
