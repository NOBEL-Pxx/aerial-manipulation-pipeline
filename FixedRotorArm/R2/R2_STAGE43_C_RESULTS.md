# R2 Stage 4.3 C 阶段结果

**日期：** 2026-11-30  
**范围：** 冻结 `u0`、`eta=-90°`、无墙/无接触、50 ms。  
**状态：** P43-C 已执行 C1–C3、参考点审计、力向量瞬态诊断和 `f_i(t)+qacc[6](t)` 对齐测试；参考点错配已否定；实测输入瞬时动力学闭合；关节接口 bug 已修正并完成双 50 ms 复跑；C4 未触发；P43-D 未运行。

## 1. 判定

| 项 | 判定 | 证据边界 |
|---|---|---|
| `P43_C_BASE_COM_TRACE` | DONE | 51 行，1 ms，base qpos/xpos、COM、速度、加速度 |
| `P43_C_ACCELERATION_DECOMPOSITION` | DONE | 3 组同时间口径：qacc 均值、端点速度差、瞬时 f_eff |
| `P43_C_DYNAMICS_INTERFACE` | AUDITED | `acc6` 与 `qacc` 同状态交叉验证 |
| `P43_C_MODEL_RESIDUAL` | `INSTANT_DYNAMICS_PASS` | 实际逐旋翼力 + 实测 `qacc[6]`；逐点最大残差 `4.21e-5`；这是同状态瞬时证书 |
| `P43_C_VELOCITY_INTEGRAL_CLOSURE` | `PASS_ACTUAL_TRACE` | 实际 `qacc_y` 积分与末速度误差 `3.4e-21` |
| `P43_M_REPLAY_VELOCITY_CERTIFICATE` | `PARTIAL_TRAJECTORY_DIVERGENCE` | 回放末速度差 `2.71e-5<1e-4`，但不能由同状态逐点残差上界解释 |
| `BASE_COM_STATE_MISMATCH` | `REJECTED` | `qpos[0:3] == xpos[base]` 精确成立；`qpos` 是基座 body origin |
| `P43_C_LATERAL_PREDICTION` | `FORCE_TRANSIENT_CLOSED_NMPC_UNFIXED` | 原因是首区间力向量/执行器瞬态；NMPC 仍用常数 `f_eff` 与 PD `eta_dd` |
| `P43_C_LATERAL_CAUSE` | `FIRST_INTERVAL_FORCE_TRANSIENT_CONFIRMED` | 同状态瞬时闭合；不是参考点或矩阵冻结；关节项可忽略 |
| `P43_C_ARM_TAU_INTERFACE` | `BUG_CONFIRMED` | `inverse_arm_tau(..., ETA, ...)` 将 `ETA=-90°` 当 `eta_dd` 使用；P43-N 证明该参数语义是 `eta_dd` |
| `P43_C_ARM_TAU_FIX` | `RERUN_TWO_CASES` | P43-NR 修正 C/D/I/L/M 调用方；固定 -90° 与完整五维 u0 双跑 |
| `P43_C_JOINT_ACCEL_LATERAL_CONTRIBUTION` | `NEGLIGIBLE` | 修正前后基座末速度差仅 `6.91e-8 m/s` |
| `P43_C_CORRECTED_50MS` | `NOT_TRIGGERED` | NMPC 代码/权重未改，不能声称已修正 |
| `P43_D` | `NOT_RUN` | 不具备正式验收条件 |
| `G1_B/G1_C/G1_D` | `FAIL_NOT_RERUN` | 历史失败保留 |
| `G2` | `NOT_RUN` | 不得提前启动 |

## 2. 关键数值

| 量 | \(a_x\) | \(a_y\) | \(a_z\) |
|---|---:|---:|---:|
| NMPC `a_mpc` 平均 | \(-2.2634\times10^{-4}\) | \(+5.4147\times10^{-3}\) | \(+0.531430\) |
| 基座 `qacc` 均值（对齐采样） | \(+4.1426\times10^{-3}\) | \(-3.0753\times10^{-4}\) | \(+0.526264\) |
| 基座端点 `Δv/DT` | \(+4.1426\times10^{-3}\) | \(-3.0753\times10^{-4}\) | \(+0.526264\) |
| 整机质心均值 | \(+5.075\times10^{-4}\) | \(+6.9174\times10^{-3}\) | \(+0.518310\) |

原 C1 CSV 的 `base_a_y` 均值 `-6.14e-4` 是 `mj_step` 后采样造成的错拍值；对齐采样后为 `-3.0753e-4`，状态轨迹本身不变。

末时刻：

- NMPC `v_y=+2.7073\times10^{-4}`；
- MuJoCo 基座 `v_y=-1.5376\times10^{-5}`；
- MuJoCo 整机质心 `subtree_linvel_y=+3.6685\times10^{-4}`；
- NMPC `p_y=-1.4432\times10^{-6}`，基座 `p_y=-3.0943\times10^{-6}`，质心 `p_y=+3.8919\times10^{-6}`。

NMPC 的 50 ms 平均加速度与**整机质心**同号、量级接近；与**基座原点**反号。但其瞬时 `acc6` 在 `f_eff` 下与 MuJoCo `qacc` 的基座平动分量一致：

| 分量 | `acc6` | `qacc` | 残差 |
|---|---:|---:|---:|
| \(a_y\) | \(-7.7238\times10^{-3}\) | \(-7.7238\times10^{-3}\) | \(-8.7\times10^{-19}\) |
| \(a_z\) | \(0.531449\) | \(0.531456\) | \(-7.08\times10^{-6}\) |
| \(\alpha_x\) | \(-3.04398\) | \(-3.04398\) | \(0\) |

因此：

- 源码与瞬时交叉验证支持 **NMPC 的加速度块是自由关节/基座参考**；
- 参考点审计进一步确认 `qpos[0:3] == xpos[base]`，`qpos` 是基座 body origin，不是质心，也不是 joint anchor；
- `qpos_to_state()` 没有使用 `subtree_com`、`cvel` 或 `subtree_linvel`；
- 50 ms 平均量和末速度与 COM 对齐，是**基座横向预测被模型放大/偏置**的结果，不是状态参考错配；
- 因此 `BASE_COM_STATE_MISMATCH = REJECTED`，C4 不触发；剩下的是基座横向模型误差。

### 残差定位与闭合

同状态、用实际四旋翼力和**对齐到同一时间戳的实测 `qacc[6]`** 计算：

\[
a = M_6^{-1}(gen_6 - b_6 - m_{13}\eta_{dd})
\]

冻结 `M6/b6/m13` 时，\(a_y\) 逐点残差均值 `-1.1076e-5`、最大绝对值 `4.2121e-5`；实际矩阵/实际 `qfrc_actuator` 时最大残差分别降到 `5.66e-16` / `6.94e-18`。

1 ms 回放（`P43M_CLEAN_FORCE_ETA_REPLAY`）：

| 回放 | \(a_y\) 均值 | 50 ms 末 \(v_y\) |
|---|---:|---:|
| NMPC `a_mpc` | \(+5.41469\times10^{-3}\) | \(+2.70734\times10^{-4}\) |
| 常数 `f_eff` | \(+4.62862\times10^{-3}\) | \(+2.31431\times10^{-4}\) |
| 实际逐旋翼力，`eta_dd=0` | \(-1.11329\times10^{-3}\) | \(-5.56647\times10^{-5}\) |
| 实际逐旋翼力 + 实测 `qacc[6]`，同状态瞬时 | \(-2.96452\times10^{-4}\) | 同状态线性积分 \(-1.48226\times10^{-5}\) |
| 同一输入沿模型 Euler 轨迹回放 | \(-8.49856\times10^{-4}\) | \(-4.24928\times10^{-5}\) |
| MuJoCo 实际基座 | \(-3.07528\times10^{-4}\) | \(-1.53764\times10^{-5}\) |

同状态瞬时模型积分 `-1.48226e-5` 对实际 `-1.53764e-5`，差 `5.54e-7`；Euler 回放末速度差 `-2.7116e-5`，来自回放轨迹偏离实际状态。`4.2121e-5` 是逐点残差，不是回放积分误差界。

因此证书拆开：

- `P43_C_MEASURED_INPUT_INSTANT_DYNAMICS = PASS`；
- `P43_C_VELOCITY_INTEGRAL_CLOSURE = PASS_ACTUAL_TRACE`；
- `P43_M_REPLAY_VELOCITY_CERTIFICATE = PARTIAL_TRAJECTORY_DIVERGENCE`。

### NR 关节接口修正

P43-NR 修正 `inverse_arm_tau` 调用方后，同初态双跑：

| 量 | 固定 -90° | 完整五维 u0 |
|---|---:|---:|
| 初始 `eta_dd_des` | `0` | `0.0813251` |
| `qacc[6]` 均值 | `7.6e-15` | `0.0807931` |
| 基座 `a_y` 均值 | `-3.08911e-4` | `-3.08980e-4` |
| 末 `v_y` | `-1.54455e-5` | `-1.54490e-5` |
| `∫qacc_y dt` 误差 | `3.4e-21` | `2.4e-20` |

修正前后基座末速度差 `6.91e-8 m/s`，说明关节接口错误真实存在，但其横向贡献可忽略；主因仍是首区间力向量/执行器瞬态。

NR-6 分解（同初态、冻结矩阵）：

| 回放 | 旋翼力 | 关节项 | 末 `v_y` | \(a_y\) 均值 |
|---|---|---|---:|---:|
| NMPC 自主预测 | 常数 `f_eff0` | PD `eta_dd` | `+2.31431e-4` | `+4.62862e-3` |
| 执行器瞬态 | 实测 `f_i(t)` | PD `eta_dd` | `-4.24935e-5` | `-8.49870e-4` |
| 瞬态 + 关节实测 | 实测 `f_i(t)` | 实测 `qacc[6]` | `-4.24935e-5` | `-8.49870e-4` |
| MuJoCo 实际 | 实测 `f_i(t)` | 实测 `qacc[6]` | `-1.54455e-5` | `-3.08911e-4` |

常数 `f_eff` 是预测为正的直接来源；实际力/执行器瞬态把符号翻负；当前工况下关节误差对基座横向末速度只贡献 `1e-7 m/s` 量级。剩余 `-2.70e-5` 的回放差来自回放轨迹状态偏离与模型离散，不是关节项。

原 C1 的 `d.qacc` 比状态晚一拍，导致之前的 `5.6e-4` 是采样相位残差，不是物理残差；P43-M 只改采样时序，状态轨迹与 C1 最大差 `4.36e-17`。

因此：

- `P43_C_LATERAL_CAUSE = FIRST_INTERVAL_FORCE_TRANSIENT_CONFIRMED`；
- `P43_C_JOINT_ACCEL_LATERAL_CONTRIBUTION = NEGLIGIBLE`；
- `P43_C_LATERAL_PREDICTION = FORCE_TRANSIENT_CLOSED_NMPC_UNFIXED`：NMPC 仍使用常数 `f_eff` 和 PD `eta_dd`，未使用实测输入；
- `P43_C_NMPC_AUTONOMOUS_PREDICTION = NOT_VERIFIED`；
- `BASE_COM_STATE_MISMATCH = REJECTED` 不变；
- `P43_C_CORRECTED_50MS = NOT_TRIGGERED` 不变；未改任何 NMPC 代码或权重；
- `P43_D = NOT_RUN`；`G1_B/G1_C/G1_D = FAIL_NOT_RERUN`；`G2 = NOT_RUN`。

并行发现：`stage42_audit.inverse_arm_tau(..., ETA, ...)` 把 `ETA=-90°` 当成 `eta_dd` 写入 `M[0:6,6]*eta_des`，因此 C1 的实测 `qacc[6]≈-1.5708`，而 NMPC 的 PD 项接近 0。P43-N 已从方程和数值上确认参数语义是 `eta_dd`，故接口记为 `P43_C_ARM_TAU_INTERFACE = BUG_CONFIRMED`；P43-NR 已修正调用方并双跑，修正前后横向末速度差仅 `6.91e-8 m/s`。

---

## 3. P43-A 采样异常

原 `0.01385 N` 差异已定位为窗口不一致：

- 开环平均 `8.549754 N` 使用 51 个 1 ms 样本（`0…50 ms`）；
- 修复版 `8.535906 N` 使用 25 个 2 ms 样本（`0…48 ms`），排除了 `t=50 ms`；
- 开环取同样的 25 个偶数毫秒样本，平均 `8.535911 N`；
- 同窗口差 `5\times10^{-6} N`，不是 `0.01385 N`。

所以 `P43_A_NOMINAL_FEEDFORWARD_REPLAY=PASS` 不受影响；但“完整执行器轨迹逐点等价”仍未验证，需统一 1 ms 相位后重做积分。

## 4. 下一步

`P43_C_ARM_TAU_INTERFACE` 已定性：`eta_des` 是 `eta_dd`，C1 误传参考角 `ETA`，判定 `BUG_CONFIRMED`。下一步不改控制逻辑，只做调用方修正：

1. 把 P43-C/D/I/L/M 的 `inverse_arm_tau(..., ETA, ...)` 改为传 `eta_dd`（C1 场景下 t=0 的 PD `eta_dd=0`）；
2. 修正后重跑同一 50 ms，新开轨迹，不与现有 P43-M 拼接；
3. 重跑前不升级 G1-B、不启动 G2。

在修正前，不得改 NMPC 权重、执行器模型或关节指令。
