# P43-M：实际逐旋翼力 + 实测 qacc[6] 的 1 ms 闭合测试

**日期：** 2026-11-30  
**条件：** 冻结 `u0`；`eta=-90°`；无墙/无接触；50 ms；`underactuated_arm_stage4_nowall.xml`。  
**结论：** 同状态瞬时动力学 `P43_C_MEASURED_INPUT_INSTANT_DYNAMICS = PASS`；实际轨迹速度积分 `P43_C_VELOCITY_INTEGRAL_CLOSURE = PASS_ACTUAL_TRACE`；Euler 回放证书 `P43_M_REPLAY_VELOCITY_CERTIFICATE = PARTIAL_TRAJECTORY_DIVERGENCE`。逐点 \(a_y\) 最大残差 `4.2121e-5`，回放末 \(v_y\) 差 `2.7116e-5`；前者不能直接界定后者的积分误差。

## 1. 为什么需要重采样

原 C1 在 `mj_step` 之后采样，`d.qacc` 是上一状态/上一控制区间的加速度，和同一行 `qpos/qvel` 差一拍。直接使用会得到 `5.6e-4` 级假残差。

P43-M 重跑同一 C1 控制器：每个采样状态先 `mj_forward`，再记录状态、`f_i`、`qacc[0:6]`、`qacc[6]`，然后 `mj_step`。控制器、`u0`、初始状态均不变；状态轨迹与 C1 逐点一致，最大差 `4.3585e-17`。

## 2. 模型输入

在每个 1 ms 状态 \(k\)：

- 逐旋翼力 \(f_i(t)\) 取同一状态 `mj_forward` 后的 `d.actuator_force`；
- 关节加速度取同一状态 `qacc[6]`；
- 基座方程：

\[
a_6 = M_6^{-1}\left(gen_6(f_i)-b_6-m_{13}\,qacc[6]\right)
\]

其中 `gen6` 用 NMPC 的 `H_BODY4`/推力映射；`M6/b6/m13` 分别用冻结初值和该状态实际值。

## 3. 结果

| 项 | 数值 |
|---|---:|
| 逐点冻结矩阵 \(a_y\) 残差均值 | \(-1.1076\times10^{-5}\) |
| 逐点冻结矩阵最大 \(|a_y|\) 残差 | \(4.2121\times10^{-5}\) |
| 逐点实际矩阵最大 \(|a_y|\) 残差 | \(5.66\times10^{-16}\) |
| 逐点实际 `qfrc_actuator` 最大 \(|a_y|\) 残差 | \(6.94\times10^{-18}\) |
| 1 ms 回放末 \(v_y\)（模型） | \(-4.24928\times10^{-5}\) |
| 1 ms 回放末 \(v_y\)（实际） | \(-1.53764\times10^{-5}\) |
| 末速度残差 | \(-2.7116\times10^{-5}\) |

回放对照：

| 回放 | \(a_y\) 均值 | 末 \(v_y\) |
|---|---:|---:|
| NMPC `a_mpc` | \(+5.41469\times10^{-3}\) | \(+2.70734\times10^{-4}\) |
| 常数 `f_eff` | \(+4.62862\times10^{-3}\) | \(+2.31431\times10^{-4}\) |
| 实际逐旋翼力，`eta_dd=0` | \(-1.11329\times10^{-3}\) | \(-5.56647\times10^{-5}\) |
| 实际逐旋翼力 + 实测 `qacc[6]`，同状态瞬时 | \(-2.96452\times10^{-4}\) | 按该均值线性积分 \(-1.48226\times10^{-5}\) |
| 同一输入沿模型 Euler 轨迹回放 | \(-8.49856\times10^{-4}\) | \(-4.24928\times10^{-5}\) |
| MuJoCo 实际基座 | \(-3.07528\times10^{-4}\) | \(-1.53764\times10^{-5}\) |

注意：`-2.96452e-4` 是同状态瞬时模型加速度均值，不是 Euler 回放轨迹均值；回放轨迹均值是 `-8.49856e-4`。`-2.96452e-4 × 0.05` 给出的是同状态线性积分 `-1.48226e-5`，不是回放末速度 `-4.24928e-5`。

## 4. 判定

- `P43_C_MEASURED_INPUT_INSTANT_DYNAMICS = PASS`；
- `P43_C_VELOCITY_INTEGRAL_CLOSURE = PASS_ACTUAL_TRACE`：实际 `qacc_y` 积分 `-1.53764e-5` 对末速度误差 `3.4e-21`；
- `P43_M_REPLAY_VELOCITY_CERTIFICATE = PARTIAL_TRAJECTORY_DIVERGENCE`：回放末速度差 `2.7116e-5<1e-4`，但它不是同状态逐点残差上界的直接积分结果；
- `P43_C_LATERAL_CAUSE = FIRST_INTERVAL_FORCE_TRANSIENT_CONFIRMED`；关节接口已成为 `BUG_CONFIRMED`，但其横向贡献为 `10^{-6}` 量级，`P43_C_JOINT_ACCEL_LATERAL_CONTRIBUTION = NEGLIGIBLE`；
- `P43_C_LATERAL_PREDICTION = FORCE_TRANSIENT_CLOSED_NMPC_UNFIXED`：NMPC 仍用常数 `f_eff` 与 PD `eta_dd`，未使用实测输入；
- `P43_C_CORRECTED_50MS = NOT_TRIGGERED`：只修了关节调用方，未改 NMPC 代码/权重；
- `P43_D = NOT_RUN`；`G1_B/G1_C/G1_D = FAIL_NOT_RERUN`；`G2 = NOT_RUN`。

## 5. 并行发现的接口问题

`stage42_audit.inverse_arm_tau(m, d, ETA, f_act)` 内部把传入的 `ETA=-90°` 写进 `M[0:6,6]*eta_des`，即当作关节加速度使用。C1 实测 `qacc[6]≈-1.5708 rad/s²`，而 NMPC 的 PD 项接近 0。P43-N 已定性为 `P43_C_ARM_TAU_INTERFACE = BUG_CONFIRMED`；P43-NR 已修正调用方并复跑，但修正后基座末速度只变化 `6.91e-8 m/s`，故其横向贡献可忽略。

## 6. 数据

- `P43M_CLEAN_FORCE_ETA_REPLAY.csv` — 51 行，状态、`f_i`、`qacc`、模型/实际对照、回放；
- `P43M_CLEAN_FORCE_ETA_REPLAY.json` — 完整 summary 与 rows；
- `P43K_FORCE_ETA_REPLAY.*` — 未对齐 qacc 的反例，保留；
- `P43L_EXACT_WRENCH_AUDIT.*` — 同状态 exact wrench 交叉核对。
