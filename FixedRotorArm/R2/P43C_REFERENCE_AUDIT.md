# P43-C 参考点审计：qpos / xpos / subtree_com

**日期：** 2026-11-30  
**输入：** `underactuated_arm_stage4_nowall.xml`，冻结 `u0`，`eta=-90°`，无接触，50 ms。  
**结论：** `BASE_COM_STATE_MISMATCH = REJECTED`。`qpos[0:3]` 是基座 body frame 原点，`qpos == xpos[base]` 在初始和末时刻都精确成立；NMPC 的 `p/v` 不是质心状态。  
**C4：** `NOT_TRIGGERED`；未修改任何 NMPC 代码、权重、执行器模型或关节指令。

---

## 1. MJCF / 自由关节定义

模型事实：

| 项 | 值 |
|---|---:|
| `body_pos[base]` | `[0, 0, 1]` |
| `body_ipos[base]` | `[0, 0, 0]` |
| `body_mass[base]` | `0.808 kg` |
| `jnt_type` | `0`（free joint） |
| `jnt_pos` | `[0, 0, 0]` |
| `jnt_axis` | `[0, 0, 1]` |
| `qposadr` | `0` |
| `dofadr` | `0` |
| `qpos0` | `[0, 0, 1, 1, 0, 0, 0, 0]` |

初始：

- `qpos[0:3] = [0, 0, 1]`
- `xpos[base] = [0, 0, 1]`
- `qpos - xpos = [0, 0, 0]`
- `subtree_com[base] = [1.2077e-3, 0, 1.0024758]`

50 ms 末时刻：

- `qpos[0:3] = [4.9338797e-6, -3.0943442e-6, 1.00048096]`
- `xpos[base] = [4.9338797e-6, -3.0943442e-6, 1.00048096]`
- `qpos - xpos = [0, 0, 0]`
- `subtree_com[base] = [1.2080726e-3, 3.8919e-6, 1.00295661]`

`xanchor[base]` 在初始为 `[0.05, 0, 1]`，末时刻约 `[0.0500049, 3.9196e-6, 1.0004734]`；它与 `qpos` 相差约 `-0.05 m`，说明 `qpos` 不是 joint anchor，而是 **body frame origin**。`qpos` 的 `x` 方向扰动 `1e-6 m` 使 `xpos` 精确变化 `1e-6 m`，即：

\[
\frac{\partial x_{\mathrm{base}}}{\partial q_{\mathrm{free},x}}=1
\]

`mj_jacBody(base)` 的平动块为单位阵：

\[
J_{\mathrm{body},p}=\begin{bmatrix}1&0&0\\0&1&0\\0&0&1\end{bmatrix}
\]

因此，`qpos[0:3]` 与 `xpos[base]` 是同一参考点；`qvel[0:3]` 是该点的世界系线速度。

---

## 2. 质心映射是独立的雅可比，不是状态本身

`mj_jacSubtreeCom(base)` 的平动块不是单位阵。初始和末时刻分别有非零的转动耦合项：

\[
J_{\mathrm{com},p}\approx
\begin{bmatrix}
1&0&0&0&r_z&0\\
0&1&0&-r_z&0&r_x\\
0&0&1&0&-r_x&0
\end{bmatrix}
\]

其中 `r = subtree_com - xpos = [1.2077e-3, 0, 2.47584e-3]`。

末时刻把同一 `qvel` 映射到质心：

\[
v_{\mathrm{com}}=J_{\mathrm{com}}qvel
\]

结果：

| 量 | 值 |
|---|---:|
| `qvel[0:3]`（基座） | `[2.0713e-4, -1.5376e-5, 0.0263132]` |
| `subtree_linvel`（质心） | `[2.6421e-5, 3.6685e-4, 0.0263049]` |
| `J_com @ qvel` | 与 `subtree_linvel` 逐分量一致 |
| `cvel[base]` 线速度 | `[2.2118e-4, 3.6688e-4, 0.0263053]` |

质心横向速度 `+3.6685e-4` 来自 `-r_z * omega_x` 项；基座横向速度是 `-1.5376e-5`。两者符号不同，是**同一刚体的不同参考点**，不是 NMPC 状态定义错误。

---

## 3. 对原假设的判定

原假设：

> NMPC 可能把整机质心平动加速度用于积分基座自由关节的位置与速度状态。

参考点审计结果：

- `qpos_to_state()` 取 `qpos[0:3]` 和 `qvel[0:3]`；
- `qpos[0:3]` 与 `xpos[base]` 精确相同；
- `qpos` 不是 `subtree_com`，也不是 joint anchor；
- `qpos_to_state()` 没有使用 `subtree_com`、`cvel` 或 `subtree_linvel`；
- `J_com` 只在需要质心量时另行计算，当前 NMPC 的 `f_deriv4` 没有这条路径。

因此：

\[
\boxed{\text{BASE\_COM\_STATE\_MISMATCH = REJECTED}}
\]

更准确地说：

- `P43_C_STATE_REFERENCE = BASE_ORIGIN_CONFIRMED`
- `P43_C_EXPLICIT_COM_ACCELERATION_IN_NMPC = REJECTED`
- `P43_C_CORRECTED_50MS = NOT_TRIGGERED`

---

## 4. 那为什么 NMPC 的 50 ms 平均看起来像质心？

这是**模型预测误差**，不是参考点错配。数值仍然成立：

| 量 | \(a_y\) |
|---|---:|
| NMPC `a_mpc` 平均 | \(+5.4147\times10^{-3}\) |
| 实际基座 `qacc` 均值 | \(-6.14\times10^{-4}\) |
| 实际质心加速度均值 | \(+6.9174\times10^{-3}\) |
| NMPC `X1 v_y` | \(+2.7073\times10^{-4}\) |
| 实际基座末速度 | \(-1.5376\times10^{-5}\) |
| 实际质心末速度 | \(+3.6685\times10^{-4}\) |

NMPC 预测的是基座，但它的基座横向响应被模型放大/偏置，恰好落在实际质心附近。这个“像质心”不能反过来证明状态用了质心；参考点审计已经把这条排除了。

下一步应该查的是**基座横向预测的模型误差来源**，不是继续找质心映射：

1. `Xs` 轨迹中基座 `a_y` 的时间形状，与 MuJoCo `qacc` 的同一时刻逐点对比；
2. `f_eff` 与实际 `actuator_force` 的相位差是否造成横向符号翻转；
3. `alpha_x` 预测 `-3.036` 与实际 `-3.013` 只差 `0.8%`，但基座 `a_y` 却差 `6\times10^{-3}`，需要做敏感度分解，确认是推力横向分量、重力投影还是 `M6/b6` 冻结造成的；
4. 在不动权重和执行器模型的前提下，用同一 `x0` 做 50 ms 开环模型回放，先排除“优化器解不是动力学解”的可能。

---

## 5. 影响

- 不修改 `stage41_nmpc.py`、`stage3_nmpc.py`；
- 不修改 `M6/b6/m13` 接口；
- 不重跑 C4 修正版；
- `P43_C_LATERAL_PREDICTION` 为 `FORCE_TRANSIENT_CLOSED_NMPC_UNFIXED`：参考点不是原因，实测逐旋翼力 + `qacc[6]` 的同状态瞬时动力学已闭合（`P43_C_MEASURED_INPUT_INSTANT_DYNAMICS = PASS`）；NMPC 本身未改，`P43_C_NMPC_AUTONOMOUS_PREDICTION = NOT_VERIFIED`；
- `G1_B/G1_C/G1_D/G2` 状态不变。
