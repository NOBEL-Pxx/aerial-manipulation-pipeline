# P43-C 动力学接口审计（C3）

**日期：** 2026-11-30  
**范围：** 冻结 `u0`、`eta=-90°`、无墙/无接触、单个 50 ms 区间。  
**模型：** `underactuated_arm_stage4_nowall.xml`，MuJoCo 3.3.7。  
**结论标签：** `BASE_COM_STATE_MISMATCH = REJECTED`（参考点审计见 `P43C_REFERENCE_AUDIT.md`）；`C4_CORRECTED_50MS = NOT_TRIGGERED`。

---

## 1. 源码接口事实

`stage41_nmpc.py` 的 `f_deriv4` 使用：

\[
\mathrm{acc6}=\mathrm{solve}(M_6,\ \mathrm{gen6}-b_6-m_{13}\eta_{dd})
\]

随后：

\[
a=\mathrm{acc6}[0:3],\qquad \alpha=\mathrm{acc6}[3:6]
\]

`state_mats()` 取：

- `M6 = M[0:6, 0:6]`
- `b6 = data.qfrc_bias[0:6]`
- `m13 = M[0:6, 6]`

`stage3_nmpc.py` 的 `qpos_to_state()` 取：

- 位置：`qpos[0:3]`
- 线速度：`qvel[0:3]`
- 姿态四元数：`qpos[3:7]`
- 角速度：`qvel[3:6]`

因此，NMPC 的预测状态 \((p,v)\) 名义上是**自由关节广义坐标及其导数**，不是显式的 `subtree_com` 质心状态。源码中没有 `subtree_com`、`cvel` 或 `subtree_linvel` 进入 `f_deriv4` 的路径。

---

## 2. 同一状态下的独立加速度交叉验证

在 `f_eff` 冻结、`eta=-90°`、初始静止条件下，用同一 MuJoCo 状态分别计算：

1. NMPC 的 `acc6`；
2. MuJoCo `mj_forward` 后的 `qacc[0:6]`。

结果：

| 分量 | `acc6` | `qacc` | 残差 |
|---|---:|---:|---:|
| \(a_x\) | \(-1.6723\times10^{-4}\) | \(\approx 0\) | \(-1.6723\times10^{-4}\) |
| \(a_y\) | \(-7.7238\times10^{-3}\) | \(-7.7238\times10^{-3}\) | \(-8.7\times10^{-19}\) |
| \(a_z\) | \(0.531449\) | \(0.531456\) | \(-7.08\times10^{-6}\) |
| \(\alpha_x\) | \(-3.04398\) | \(-3.04398\) | \(0\) |
| \(\alpha_y\) | \(-0.0137814\) | \(-0.0079186\) | \(-5.8628\times10^{-3}\) |
| \(\alpha_z\) | \(0.155165\) | \(0.155165\) | \(2.6\times10^{-15}\) |

\(a_y\) 的平动主分量完全一致；\(a_x\) 约 \(1.7\times10^{-4}\ \mathrm{m/s^2}\)，\(a_z\) 约 \(7\times10^{-6}\ \mathrm{m/s^2}\)，均属当前 `eta_dd`/耦合项离散误差量级。\(\alpha_y\) 的 \(5.86\times10^{-3}\ \mathrm{rad/s^2}\) 差异来自 `m13*eta_dd` 与 `qacc` 中关节加速度的取法，未影响横向主结论。

**这一项确认：** `M6,b6,m13` 给出的 `acc6` 就是同一状态下 MuJoCo 自由关节块的 `qacc`，其平动分量是**基座自由关节参考**，不是 `subtree_com` 质心加速度。

---

## 3. 50 ms 平均量的参考点对比

对同一 50 ms 窗口、同一 `u0`：

| 量 | \(a_x\) | \(a_y\) | \(a_z\) |
|---|---:|---:|---:|
| NMPC `a_mpc` 平均 | \(-2.2634\times10^{-4}\) | \(+5.4147\times10^{-3}\) | \(+0.531430\) |
| MuJoCo 基座 `qacc` 均值（1 ms 窗） | \(+4.1208\times10^{-3}\) | \(-6.14\times10^{-4}\) | \(+0.518473\) |
| MuJoCo 基座端点速度差 `Δv/DT` | \(+4.1426\times10^{-3}\) | \(-3.075\times10^{-4}\) | \(+0.526264\) |
| MuJoCo 整机质心加速度均值 | \(+5.075\times10^{-4}\) | \(+6.9174\times10^{-3}\) | \(+0.518310\) |

横向：

- NMPC：\(+5.4147\times10^{-3}\)；
- 基座 `qacc` 均值：\(-6.14\times10^{-4}\)；
- 基座端点速度差：\(-3.075\times10^{-4}\)；
- 整机质心：\(+6.9174\times10^{-3}\)。

NMPC 的横向平均加速度与**整机质心**同号且量级接近，与**基座原点**反号。末时刻速度同样：

- NMPC `X1 v_y = +2.7073\times10^{-4}`；
- MuJoCo 基座 `v_y = -1.5376\times10^{-5}`；
- MuJoCo 整机质心 `subtree_linvel_y = +3.6685\times10^{-4}`（参考点审计同一 50 ms 运行）；P43-B 独立运行的值不应与本表混用。

但同一 NMPC 轨迹的末位置：

- NMPC `X1 p_y = -1.4432\times10^{-6}`；
- MuJoCo 基座 `p_y = -3.0943\times10^{-6}`；
- MuJoCo 整机质心 `p_y = +3.8919\times10^{-6}`。

位置更像基座，速度更像质心。这使“NMPC 显式用质心加速度积分基座状态”这一简单说法**不能由源码和瞬时交叉验证直接证实**；但 50 ms 平均量和末速度的质心对齐又不能忽略。

---

## 4. 参考点审计：`qpos` 就是 `xpos[base]`

显式 `mj_forward` 后同一末时刻：

- `qpos[2] = 1.00048096`；
- `xpos[base][2] = 1.00048096`；
- `subtree_com[base][2] = 1.00295661`。

\[
qpos - xpos[base] = [0, 0, 0]
\]

\[
subtree\_com_z-qpos_z \approx 2.476\times10^{-3}\ \mathrm m
\]

`body_pos=[0,0,1]`、`body_ipos=[0,0,0]`、`jnt_pos=[0,0,0]`，`mj_jacBody(base)` 的平动块为单位阵；`qpos` 的 `x` 扰动 `1e-6 m` 使 `xpos` 精确变化 `1e-6 m`。`xanchor` 在 `x=+0.05`，与 `qpos` 相差 `-0.05 m`，说明 `qpos` 是 body frame origin，不是 joint anchor。

C1 CSV 的 `base_xpos_p_z` 在同一末样本记录为 `1.00045464`，与显式 `mj_forward` 后的 `1.00048096` 不一致；这是采样/刷新差异，参考审计以 `mj_forward` 后为准。C1 的 `base_p` 来自 `qpos`，不受该列影响。

因此，`qpos_to_state()` 送入 NMPC 的 `p/v` 是**基座 body frame origin**；P43-B 的 `xpos[base]` 是同一个参考点，`subtree_com` 才是另一个点。

**当前判定：**

- `P43_C_FREE_JOINT_ACCEL_REFERENCE = BASE_ORIGIN`（源码与瞬时 `qacc` 交叉验证支持）；
- `P43_C_EXPLICIT_COM_ACCELERATION_IN_NMPC = REJECTED`；
- `P43_C_STATE_REFERENCE = BASE_ORIGIN_CONFIRMED`（`qpos == xpos[base]`，`qpos_to_state` 取 `qpos/qvel`）；
- `BASE_COM_STATE_MISMATCH = REJECTED`（不是 `PLAUSIBLE_NOT_CONFIRMED`）。

---

## 5. C2 的可使用与不可使用部分

**可使用：**

- `acc6` 与 `qacc` 的同状态瞬时对比；
- NMPC 平均 `a_mpc`、基座 `qacc` 均值、基座端点速度差、整机质心加速度均值四方对照；
- NMPC 末速度与基座/质心末速度的对照。

**不可使用：**

- 旧 `P43C_ACCELERATION_DECOMPOSITION.csv` 中的 `com_static_eff` 旧列（漏了 \(\alpha\times r\)），已废弃；
- 旧 `com_avg`（端点位置差）不能代表 50 ms 平均加速度，已改为 1 ms 窗内 `com_a` 均值；
- `base_avg` 与 `com_avg` 不同时间口径的旧对照，已拆为 `interval_qacc_base`、`interval_velocity_base`、`instantaneous_eff` 三行。

修正后的 `P43C_ACCELERATION_DECOMPOSITION.csv` 与 `P43C_SUMMARY.json` 已重新生成。

---

## 6. C4 门控

C4 的触发条件是“确认参考点错配”。参考点审计已经确认 `qpos == xpos[base]`，`qpos_to_state()` 取的是基座 body frame origin，不是 `subtree_com`，因此不存在需要修正的参考点错配：

- **未修改** `stage41_nmpc.py` 的 `state_mats()`、`f_deriv4()`；
- **未修改** `stage3_nmpc.py` 的 `qpos_to_state()` / `state_to_qpos()`；
- **未修改** NMPC 权重、执行器模型、关节指令；
- **未重跑** 修正版 NMPC 50 ms 对照；关节调用方已由 P43-NR 修正并双跑，NMPC 常数 `f_eff` 未动。

`P43C_CORRECTED_50MS.json` 记录为 `NOT_TRIGGERED`，不是“修正后通过”。

---

## 7. 闭合结果：实测输入已闭合，NMPC 仍用近似输入

参考点审计确认：`qpos` 是基座 body frame origin，`qpos == xpos[base]`；`subtree_com` 是另一个点，`subtree_linvel = J_com qvel`。“NMPC 把质心加速度用于基座状态”已被否定，C4 不触发。

P43-M 用同一 C1 控制器的重采样轨迹（只把 `d.qacc` 对齐到同一状态，状态轨迹与 C1 最大差 `4.36e-17`）做闭合：

- 实际逐旋翼力 + 实测 `qacc[6]`，冻结 `M6/b6/m13`：逐点 `a_y` 残差均值 `-1.1076e-5`，最大绝对值 `4.2121e-5`；
- 实际矩阵 / 实际 `qfrc_actuator`：最大残差 `5.66e-16` / `6.94e-18`；
- 1 ms 回放末 `v_y=-4.24928e-5`，实际 `-1.53764e-5`，差 `-2.7116e-5`。

因此 `P43_C_MEASURED_INPUT_INSTANT_DYNAMICS = PASS`，`P43_C_LATERAL_CAUSE = FIRST_INTERVAL_FORCE_TRANSIENT_CONFIRMED`。原 C1 的 `5.6e-4` 是 `d.qacc` 晚一拍的采样残差，不是物理残差。

仍不把 `P43_C_LATERAL_PREDICTION` 记为 NMPC 通过：NMPC 本身仍用常数 `f_eff` 和 PD `eta_dd`，未使用实测输入，故记为 `FORCE_TRANSIENT_CLOSED_NMPC_UNFIXED`。

并行发现 `stage42_audit.inverse_arm_tau(..., ETA, ...)` 把 `ETA=-90°` 当作 `eta_dd` 使用，导致 C1 实测 `qacc[6]≈-1.5708`，而 NMPC PD 项≈0；P43-N 已定性为 `P43_C_ARM_TAU_INTERFACE = BUG_CONFIRMED`。P43-NR 已修正调用方并完成固定 -90°/完整五维 u0 双跑，修正前后基座末速度差仅 `6.91e-8 m/s`，故 `P43_C_JOINT_ACCEL_LATERAL_CONTRIBUTION = NEGLIGIBLE`。  
在此之前不调权重、不改执行器模型、不重跑 G1-B、不启动 G2。
