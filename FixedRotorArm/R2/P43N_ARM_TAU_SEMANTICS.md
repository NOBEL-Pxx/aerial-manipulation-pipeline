# P43-N：`inverse_arm_tau` 的 `eta_des` 语义定性

**日期：** 2026-11-30  
**对象：** `stage42_audit.inverse_arm_tau(m, d, eta_des, f_act)` 及 P43-C 的调用点。  
**结论：** `eta_des` 的数学语义是 **关节角加速度 \(\eta_{dd}\)**，不是关节角 \(\eta\)。C1 传入 `ETA=-90°=-1.5708 rad`，属于调用方语义错误。`P43_C_ARM_TAU_INTERFACE = BUG_CONFIRMED`。

## 1. 方程级证据

函数体内：

```python
a_b = solve(M[0:6,0:6], gen6 - b[0:6] - M[0:6,6]*eta_des)
tau = b[6] + M[6,0:6] @ a_b + M[6,6]*eta_des
```

这是加速度层方程

\[
M_{6\times6}\,a_b + b_6 + M_{6,13}\,\eta_{dd} = gen_6
\]

的消元，以及关节力矩

\[
\tau = b_6 + M_{13,6}\,a_b + M_{13,13}\,\eta_{dd}
\]

的求解。`eta_des` 与质量矩阵相乘，量纲必须是 `rad/s²`；若传角度 `rad`，量纲不成立。

数值验证（`P43N_ARM_TAU_SEMANTICS.json`，t=0，实际四旋翼力 `8.12268 N`）：

| 传入 `eta_des` | 返回 `tau_cmd` | `mj_forward` 后 `qacc[6]` |
|---|---:|---:|
| `ETA=-1.5707963` | `-3.9754e-4 N·m` | `-1.5707963` |
| `0.0` | `3.37e-17 N·m` | `0.0` |
| PD `eta_dd=0.0` | `3.37e-17 N·m` | `0.0` |

`qacc[6]` 与传入值逐位相等，说明该参数直接决定关节加速度，而不是关节角。

## 2. 调用点语义对照

| 调用点 | 实参 | 语义 |
|---|---|---|
| `stage41_single_step.py:46` | `r['eta_ddot_mpc']` | 正确：MPC 的关节加速度 |
| `stage43_a.py:301` | `r2['eta_ddot_mpc']` | 正确：MPC 的关节加速度 |
| `stage42_lateral.py:42` | `0.0` | 正确：零关节加速度 |
| `stage43_b.py:111` | `0.0` | 正确：零关节加速度 |
| `stage43_c.py:110` | `ETA`（参考角） | **错误**：把 `-90°` 当加速度 |
| `stage43_d_ref_audit.py:53` | `math.radians(-90.0)` | **错误**：同一误用 |
| `stage43_i_same_state.py:53` | `ETA` | **错误**：同一误用 |
| `stage43_l_exact_wrench.py:79` | `ETA` | **错误**：同一误用 |
| `stage43_m_clean_replay.py:69` | `ETA` | **错误**：同一误用 |

`stage43_a.py` 的 `run_open_loop(..., eta_des)` 参数名同样容易误导，但其调用方传入的是 `eta_ddot_mpc`，语义正确。

## 3. 对 P43-C 的影响

t=0 时：

- `eta=-1.5707963`，`eta_dot=0`，`eta_cmd=-1.5707963`；
- NMPC 的 PD 项：`4.0*(eta_cmd-eta)-0.2*eta_dot = 0`；
- 但 C1 把 `ETA=-1.5707963` 当 `eta_dd` 传入，实测 `qacc[6]` 也被驱动到 `-1.5707963`。

这不是采样伪值，而是接口误用的真实结果。P43-M 的 50 点 `qacc[6]` 均值为 `-1.57338`、范围 `[-1.57642, -1.57047]`，几乎全程贴着 `ETA=-1.5708`，而不是 NMPC PD 预测的 0。P43-M 用实测 `qacc[6]` 作为输入，因此闭合测试本身成立；但 NMPC 的 PD 预测约为 0，和实际 `-1.5708` 不一致，这一项确实通过关节—基座耦合影响横向瞬态。

## 4. 判定与边界

- `P43_C_ARM_TAU_INTERFACE = BUG_CONFIRMED`；
- 函数本身的方程不需要改；需要改的是调用方：应传 `eta_dd`（C1 场景下为 PD 的 `eta_dd`，t=0 时为 0），不能传参考角 `ETA`；
- 本轮只做语义定性，**未修改任何源码、未重跑 50 ms、未改 NMPC 权重**；
- 由于修正会改变 C1 的关节加速度和横向轨迹，修正后的 50 ms 必须单独重跑，不能与现有 `P43-M` 轨迹拼接；
- `P43_C_CORRECTED_50MS` 仍为 `NOT_TRIGGERED`，`P43_D=NOT_RUN`，`G1_B/G1_C/G1_D/G2` 状态不变。

## 5. 数据

- `P43N_ARM_TAU_SEMANTICS.json` — 三组 `eta_des` 的 `tau`、`qacc[6]` 对照；
- `stage43_n_arm_tau_semantics.py` — 可复现脚本；
- `P43M_CLEAN_FORCE_ETA_REPLAY.csv` — C1 对齐 trace，首行 `eta_dd=-1.5708`、`qacc_joint=-1.5708`。
