# P43-NR：关节接口修正、双 50 ms 复跑与速度积分审计

**日期：** 2026-11-30  
**范围：** 冻结 `u0` 的 50 ms、无墙/无接触；`underactuated_arm_stage4_nowall.xml`。  
**结论：** 关节接口错误已修正并复跑；但修正后横向基座响应几乎不变。`P43-C` 的横向差异主因仍是首区间力向量/执行器瞬态，不是关节加速度误用。P43-M 的“末速度不一致”是报告口径混用，不是回放算术错误；瞬时证书与回放证书必须分开。

## 1. 对评审意见的核对

评审提出的核心判断成立：`inverse_arm_tau` 的第三个参数是 \(\eta_{dd}\)，C1 传入了参考角 `ETA=-90°`。P43-N 已用方程和数值双重确认，判定 `P43_C_ARM_TAU_INTERFACE = BUG_CONFIRMED`。

但评审对 P43-M 的算术核对用错了均值：

| 量 | 数值 | 含义 |
|---|---:|---|
| `A_y_mean` | `-2.96452e-4` | **同状态瞬时**模型加速度均值，不是回放轨迹均值 |
| `A_y_mean * 0.05` | `-1.48226e-5` | 若沿**实际状态轨迹**线性积分，得到的是这个速度 |
| MuJoCo 实际末速度 | `-1.53764e-5` | 同一实际轨迹的末速度 |
| 实际 `qacc_y` 积分 | `-1.53764e-5` | 与末速度误差 `3.4e-21` |
| `replay_a_y_model_mean` | `-8.49856e-4` | **Euler 回放轨迹**上的模型加速度均值 |
| `replay_a_y_model_mean * 0.05` | `-4.24928e-5` | 与报告的模型末速度逐位一致 |

所以 `-2.96452e-4 × 0.05 = -1.482e-5` 并不对应 `-4.249e-5`；后者对应的是 `-8.49856e-4 × 0.05`。P43-M 的回放末速度与自己的回放均值是自洽的。

评审指出的另一件事成立：`4.2121e-5` 是**同一实际状态**上的逐点残差最大绝对值，不能用来界定 Euler 回放轨迹的积分误差。它沿实际轨迹积分得到的上界约 `2.106e-6`；实际同状态积分误差是 `5.538e-7`。回放末速度误差 `2.7116e-5` 来自回放轨迹本身偏离实际状态，不是逐点残差直接累积。

因此证书拆分为：

- `P43_C_MEASURED_INPUT_INSTANT_DYNAMICS = PASS`：同一状态下 \(M,b,\tau,\ddot\eta\) 与 MuJoCo `qacc[0:6]` 一致；
- `P43_C_VELOCITY_INTEGRAL_CLOSURE = PASS_ACTUAL_TRACE`：实际 `qacc_y` 积分与末速度误差 `3.4e-21`；
- `P43_M_REPLAY_VELOCITY_CERTIFICATE = PARTIAL_TRAJECTORY_DIVERGENCE`：末速度差 `2.71e-5<1e-4`，但它不是同轨迹逐点残差的积分结果；
- `P43_C_NMPC_AUTONOMOUS_PREDICTION = NOT_VERIFIED`。

## 2. NR 双测试

修正内容：

- `stage42_audit.inverse_arm_tau` 参数改名为 `eta_dd_des`，并新增 `arm_pd_eta_dd()`；
- `stage43_c.py`、`stage43_d_ref_audit.py`、`stage43_i_same_state.py`、`stage43_l_exact_wrench.py`、`stage43_m_clean_replay.py` 的调用改为传 PD 角加速度；
- 原先直接传 `ETA` 的调用点已不存在；`stage43_d` 中的重复角度常量也改为 `eta_dd_des`。

复跑在相同初态、相同四旋翼 `u0[0:4]` 下进行，两个独立实验：

1. **关节固定 -90°**：`eta_cmd=ETA`；初始 `eta_dd_des=0`；
2. **完整五维 u0**：`eta_cmd=u0[4]=-1.55046505`；初始 `eta_dd_des=0.08132512`。

结果：

| 项 | 关节固定 -90° | 完整五维 u0 |
|---|---:|---:|
| 初始 `eta_dd_des` | `0.0` | `0.08132512` |
| `qacc[6]` 均值 | `7.62e-15` | `0.08079312` |
| `max_abs_qacc_joint_minus_des` | `2.14e-13` | `1.46e-13` |
| 实际基座 `a_y` 均值 | `-3.08911e-4` | `-3.08980e-4` |
| 实际末 `v_y` | `-1.54455e-5` | `-1.54490e-5` |
| `∫qacc_y dt` | `-1.54455e-5` | `-1.54490e-5` |
| 积分误差 | `3.4e-21` | `2.4e-20` |
| `max_abs_A_res`（冻结矩阵） | `4.7080e-5` | `4.7325e-5` |
| `max_abs_B_res`（实际矩阵） | `3.26e-16` | `4.86e-16` |

积分口径：`qacc_y` 取 0–49 ms 的 50 个左端点，`sum × 1 ms` 与 `mj_step` 50 次后的末 `v_y` 对齐；不把 50 ms 端点重复计入。

### 2.1 NR-6 分解：常数 `f_eff`、实际力、关节加速度

同一初态，用冻结 `M6_0,b6_0,m13_0` 做三种模型回放，再对比 MuJoCo 实际：

| 回放 | 旋翼力 | 关节项 | 末 `v_y` | \(a_y\) 均值 |
|---|---|---|---:|---:|
| NMPC 自主预测 | 常数 `f_eff0` | PD `eta_dd` | \(+2.31431\times10^{-4}\) | \(+4.62862\times10^{-3}\) |
| 执行器瞬态 | 实测 `f_i(t)` | PD `eta_dd` | \(-4.24935\times10^{-5}\) | \(-8.49870\times10^{-4}\) |
| 执行器瞬态 + 关节实测 | 实测 `f_i(t)` | 实测 `qacc[6](t)` | \(-4.24935\times10^{-5}\) | \(-8.49870\times10^{-4}\) |
| MuJoCo 实际 | 实测 `f_i(t)` | 实测 `qacc[6](t)` | \(-1.54455\times10^{-5}\) | \(-3.08911\times10^{-4}\) |

`f_eff0=[2.15505154,2.11152948,2.15502788,2.14112455]`，和 `8.562733 N`。冻结耦合向量为

\[
m_{13}=[\,2.05\times10^{-3},\ 0,\ -4.34\times10^{-19},\ 0,\ 2.80\times10^{-4},\ 0\,]
\]

其基座 \(y\) 分量精确为 0。这是第二、三行在当前冻结矩阵下基座 \(y\) 到 `1e-15` 相同的直接原因：本工况的关节加速度项不直接驱动基座横向；旧 bug 的横向效应只能通过姿态/状态间接耦合，故为 `1e-6` 量级。

因此 NR-6 的三个量分开：

- **常数 `f_eff` 的贡献**：`+2.31e-4 m/s`，是 NMPC 预测为正的直接来源；
- **实际逐旋翼力/执行器瞬态的贡献**：把 `+2.31e-4` 推到 `-4.25e-5`，量级约 `2.7e-4 m/s`；
- **关节加速度误用的贡献**：在当前工况为 `1e-6 m/s²` 量级；固定 -90° 与完整 u0 的末速度差 `3.47e-7 m/s`，相对旧轨迹 `6.91e-8 m/s`，`NEGLIGIBLE`；
- 剩余 `-2.70e-5 m/s` 的模型回放与实际差，来自回放轨迹状态偏离和模型离散，不是关节项。

两个实验的横向末速度只差 `3.47e-7 m/s`。与旧 P43-M 的 `-1.53764e-5` 相比，关节固定修正后的差也只有 `6.91e-8 m/s`。说明：

- 关节接口错误确实改变关节加速度（旧 `qacc[6]≈-1.5708`，修正后 `≈0` 或 `≈0.0813`）；
- 但该关节加速度对基座横向的反作用只有 `10^{-6}` 量级，**不是** `5e-4` 级横向差异的来源；
- P43-M 的同状态横向方程一致性成立；旧 `5.6e-4` 仍是 C1 `d.qacc` 晚一拍的采样相位问题，但整段 Euler 回放不能因此升级为速度积分证书。

## 3. 修正后的判定

- `P43_A_NOMINAL_FEEDFORWARD_REPLAY = PASS`（限 50 ms 冻结 `u0`、无接触、单初态）
- `P43_B_BASE_COM_IDENTITY = PASS`（限工程精度，最大残差 `1.56e-4 m/s²`）
- `BASE_COM_STATE_MISMATCH = REJECTED`
- `P43_C_ARM_TAU_INTERFACE = BUG_CONFIRMED`
- `P43_C_ARM_TAU_FIX = RERUN_TWO_CASES`
- `P43_C_MEASURED_INPUT_INSTANT_DYNAMICS = PASS`
- `P43_C_VELOCITY_INTEGRAL_CLOSURE = PASS_ACTUAL_TRACE`
- `P43_M_REPLAY_VELOCITY_CERTIFICATE = PARTIAL_TRAJECTORY_DIVERGENCE`
- `P43_C_FORCE_TRANSIENT_CONTRIBUTION = SUPPORTED`
- `P43_C_JOINT_ACCEL_LATERAL_CONTRIBUTION = NEGLIGIBLE`
- `P43_C_LATERAL_CAUSE = FIRST_INTERVAL_FORCE_TRANSIENT_CONFIRMED`
- `P43_C_NMPC_AUTONOMOUS_PREDICTION = NOT_VERIFIED`
- `P43_C_CORRECTED_50MS = NOT_TRIGGERED`：只修了关节调用方，未修 NMPC 的常数 `f_eff` / PD 预测
- `P43_D = NOT_RUN`；`G1_B/G1_C/G1_D = FAIL_NOT_RERUN`；`G2 = NOT_RUN`
- `UNDERACTUATED_CONTACT_BASELINE = NOT_ESTABLISHED`

NMPC 首区间预测仍是 `v_y=+2.70734e-4`，修正后实际仍为 `-1.54e-5`，差距约 `2.86e-4`。这条差距不能归因于关节接口；它仍需在 NMPC 的 `f_eff` 首区间力向量和执行器瞬态上闭合。

## 4. 验证与产物

独立读取两份 CSV 复核：51 行、`t=0–0.05 s`；`qacc_y` 用 50 个左端点积分得到固定 case `-1.54455e-5`、full u0 `-1.54490e-5`，与末 `v_y` 误差分别为 `3.4e-21`、`2.4e-20`；`A_res` 均值与最大值、`B_res` 最大值均与 JSON 汇总一致。`P43NR_SUMMARY.json` 可被重新解析，所有 R2 JSON 通过 JSON 解析检查。

- `P43NR_ARM_INTERFACE_AND_INTEGRAL_AUDIT.md` — 本文件；
- `P43NR_SUMMARY.json` — 两案例汇总、`f_eff0`、`m13_0`、NR-6 分解；
- `P43NR_joint_fixed_eta_50MS.csv`、`P43NR_full_u0_50MS.csv` — 新轨迹逐 1 ms 数据；
- `ca_nmpc/stage43_nr_arm_interface.py` — 复现脚本；
- `P43M_CLEAN_FORCE_ETA_REPLAY.csv` / `.json` — 旧轨迹保留；其 `A_y_mean`、`replay_a_y_model_mean` 必须分开引用。
