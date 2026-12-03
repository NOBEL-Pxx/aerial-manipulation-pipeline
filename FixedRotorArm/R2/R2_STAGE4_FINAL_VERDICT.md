# R2 Stage 4 — 最终判定

结论先行：

```text
FULL_PAPER_METHOD_VERIFIED = FALSE
FULL_G2_TASK_PASS = FALSE
G1_A_HOVER = PASS
G1_B_LATERAL = FAIL
G1_C_ARM_WITH_FULL_EE = FAIL
G1_D_NO_CONTACT_APPROACH = FAIL
FORMAL_G2 = NOT_RUN (blocked by G1-D)
STAGE3_IMMUTABLE = CONFIRMED BY SHA-256
```

Stage 4 完成了对 Stage 3 失败机制的隔离，修掉了两个真实的接口错误，但没有让完整论文方法（完整 EE 位置/指向代价 + 多体预测 + 接触力控制）在自洽的欠驱动模型中稳定闭环。没有用关闭 EE 代价、调权重或放宽 G2 条件来制造通过。

## 1. P0 指标口径

Stage 3 的 `force_rmse_n=3.3450` 只能作为历史常数：

```text
HISTORICAL_CONSTANT_1N_ALL_CONTACT_RMSE = 3.3450 N
```

正式指标：

```text
FORCE_RMSE_TIME_ALIGNED       = 1.5898276654984678 N
FORCE_RMSE_HOLD_ALL_SAMPLES   = 1.4516093461869921 N
FORCE_ESTIMATION_RMSE_HOLD    = 1.3427167626392147 N
CONTACT_DUTY_CYCLE_HOLD       = 0.7248
ACTUAL_NMPC_SOLVE_COUNT       = 2000
```

64 个接触连通分量、累计 3.348 s、首末跨度 13.456 s、最长连续 0.528 s 已复算一致。无接触零偏均值 0.014134 N。旋翼饱和 865 / 10000（8.65%）。

`ACTUAL_NMPC_SOLVE_COUNT=2000` 是硬修正：10,000 个 500 Hz 控制采样每 5 个共享一次求解，不能写成 10,000 次求解，也不能写成 500。

## 2. P1 预接触时间线：首错不在 5.499 s

4.0–5.5 s、2 ms 间隔、750 行同步表已生成。

| 事件 | 时刻 |
|---|---:|
| 最早持续 `|a_actual-a_des| > 0.5` | **4.309 s** |
| 最早持续 `|a_actual-a_des| > 1.0` | **4.697 s** |
| 最早持续 `alloc_residual > 0.05` | **4.807 s** |
| 首次姿态 12° | **4.351 s** |
| 首次饱和 | **4.703 s** |
| 首次真实接触 | **5.499 s** |

因此 Stage 3 的“首次接触 5.499 s 是控制器第一处错误”不成立。首次持续模型/控制残差在 4.309 s，早于姿态越界和饱和。接触前 `alpha_cmd_y` 已从 -21.7 摆到 +495.7 rad/s²，`a_des_x` 在 ±1 m/s² 间反复换向。

## 3. P2 四组诊断：根因是控制器集成，不是墙或接近速度

D1（恒定位置参考、保留墙、Stage 3 控制器，0–6 s）：

```text
max_att = 33.3920°
first_att_12deg = 4.351 s
first_saturation = 4.703 s
```

D2（移除墙面碰撞、保留原 G2 前段参考）：

```text
max_att = 34.4761°
first_att_12deg = 4.351 s
first_saturation = 4.703 s
contact_samples = 0
```

D1/D2 的首次事件时刻完全一致，说明墙不是首次失稳的必要原因。D1 没有接近段仍然在同一时刻越界，说明接近速度也不是原因。

D3（无墙 + 理想执行器，`IDEAL_ACTUATOR_DIAGNOSTIC_ONLY`）：

```text
max_att = 10.0671°（未到 12°，但持续漂移）
first_saturation = 0.221 s
saturation_samples = 1939
max |x| = 0.2422 m
```

去掉执行器滞后没有改善闭环，饱和反而更早，执行器滞后不是根因。D3 不得计作任何任务通过。

D4（估计器离线单位测试，`all_pass=true`）：

```text
无接触自由飞行均值 0.00402 N
静态 1 N 均值 0.93449 N
0.1 s 脉冲峰值 0.34722 N，尾段 0.00684 N
无接触臂运动均值 0.01738 N，max 0.70443 N
俯仰/旋翼阶跃均值 -0.00954 N，std 0.72465 N
Stage 3 旧符号估计器对同一 1 N 输出 -0.93449 N
```

旧符号估计器把真实 `+x` 反力精确估成负值，`max(0,·)` 后为 0。Stage 3 的 `E_N=-x` 是真实符号错误，Stage 4 改为 `N_CONTACT=+x`。但估计器本身在脉冲和臂运动下有明显延迟/串扰，不能当作高带宽接触传感器。

## 4. P3 EE 代价：参考修了，完整代价仍然失败

Stage 3 `G1-C_EE_FAIL` 的因果链已复算：首次饱和 2.035 s 时分配残差仅 0.0062，`alpha_cmd=225.75 rad/s²`（`use_ee=False` 对照 0.377），`|e_n|=0.0826`，指向代价 1.3646。失败来自参考不一致 + 指向坐标系错误 + NMPC 预测缺臂反作用，而不是分配器先坏。

Stage 4 已实现：

```text
p_ee_ref = p_base_ref + R_ref · r_ee(eta_ref)
n_ee_ref = R_ref · n_arm(eta_ref)
e_n     = R(q) · n_arm(eta) - n_ee_ref
p_ref   连续，无 t=0 阶跃
```

G1-C 复测仍失败：

```text
first alloc_residual > 0.05 = 2.061 s
first saturation             = 2.067 s
first attitude 12°           = 2.555 s
max attitude                 = 117.096°
saturation samples           = 3798 / 5000
max alloc residual           = 29.910
max |alpha_cmd|              = 223.418 rad/s²
final position               = [0.260, 0, 4.282] m
```

与 Stage 3 不同，Stage 4 的首次分配残差超限发生在首次饱和之前，说明 NMPC 目标先不可分配。完整 EE 代价在臂开始从 -90° 转向 -60°、基座 y 参考 0.02 m 时仍把闭环推入多目标冲突。

结论：不能关闭 EE 代价宣称论文完整方法通过；G1-C 记为 `FAIL_WITH_FULL_EE_COST`。

## 5. P4 多体预测：完整 7×7 构造成功但 IPOPT 不可解

完整 7×7 的 `M7` 最小特征值 2.5135e-4，Schur 条件数 261.3，关节惯量 2.80125e-4 kg·m²，关节力矩 ±0.5 N·m。IPOPT 100 次迭代后约束违反 12.4 m、对偶不可行 2.4e13，无法闭环。

闭环使用 M6（基座 6×6 + M13 臂反作用 + 关节 PD 加速度）。它比 Stage 3 的无臂反作用前进了一步，但关节加速度是近似，标 `PAPER_FIDELITY_LIMITED`、`INDEPENDENT_PAPER_REIMPLEMENTATION`。

M6 与 MuJoCo 一步/多步误差：

```text
固定臂悬停 1 步：位置 0.00318 m，姿态 0.0619°，关节 0.00109 rad
固定臂悬停 20 步：位置 0.67712 m，姿态 38.598°
关节 5° 小阶跃 1 步：位置 0.00616 m，姿态 9.862°，关节 1.823 rad
```

关节阶跃一步误差 1.82 rad，说明关节加速度模型与 MuJoCo 严重不一致；多步误差到米级。完整 7×7 悬停一步与 M6 相同（0.00318 m / 0.0619°），20 步 0.7796 m / 6.04°，说明一步基座精度受执行器冷启动主导，不是 M6/M7 结构差异。Stage 4.1 对齐执行器初态后，M6 20 步 1.69e-14 m，而 M7 仍 0.4905 m；这进一步说明 M7 的多步问题主要来自冻结 `M(q), b(q,v)` 与关节耦合积分，而不是 7×7 代数块本身。完整 7×7 的标签应保持 `FULL7_FORMULATION_ATTEMPTED / SOLVER_FAILED / CAUSE_NOT_ISOLATED`。

## 6. P5 G1 验收

| 用例 | 结果 | 关键数字 |
|---|---|---|
| G1-A 3 s | **PASS** | max 位置 7.61e-6 m，姿态 0°，饱和 0，alloc 2.07e-15 |
| G1-B 3 s | **FAIL** | max 位置 0.1000 m，final 0.1000 m；参考 y 到 0.1 m 但机体 y 始终 0 |
| G1-C 4 s（完整 EE） | **FAIL** | 首次饱和 2.067 s，姿态 117.096°，饱和 3798，alloc 29.91 |
| G1-D 10 s（无接触接近） | **FAIL** | 首次 alloc>0.05 0.523 s，首次姿态 12° 0.537 s，首次饱和 0.545 s；最终位置 331.75 m、姿态 179.93°、16120 个旋翼饱和样本、NMPC 失败 10.9% |

Stage 4 的关键正向结果只有 G1-A，而且它的通过不能解释成交付接口已修好。Stage 4 把 `a_des` 从 `X1-X0` 改为 `FD4_FUN(x0,u0,f_meas)`，但 `f_eff` 仍是实测旋翼力，`u0` 只进入关节角通道；悬停时实测力恰好接近目标，所以 G1-A 通过，G1-B/C/D 中 `u0` 的推力差仍没有进入 `a_des`。这是 Stage 4.1 必须继续拆开的接口错误，不是已完成的修复。

G1-B 的直接原因已在 Stage 4.1 单步对照中定位：同一横向参考下，Stage 3 的 `u0` 四旋翼力和 8.0710 N、`a0_y=+0.0442 m/s²`；Stage 4 的 `u0` 力和仅 1.1489 N，`u4=-0.08730 rad` 撞上 ±5° 下界，`a0_y=0`，首步预测 y 位移 3.19e-20 m。Stage 4 的 `a_des` 仍取实测旋翼力，`u0` 差动没有进入 `a_des`；这不是“多体耦合导致横向不可行”。完整证据见 `R2_STAGE41_CONSISTENCY_AUDIT.md`。

G1-D 的失败更早：0.523 s 分配残差已越过 0.05，0.537 s 姿态越过 12°，0.545 s 饱和；2.253 s z 变负，最终位置误差 331.75 m、姿态 179.93°、16120 个旋翼饱和样本、NMPC 失败 10.9%。这不是“接近墙时碰到墙”，因为 G1-D 的参考末端被限制在接触平面前 1 mm，且失败发生在 0.5 s，远早于接近段结束。

G1-D 未通过，按止损规则不得开始正式 G2。因此 Stage 4 没有执行 20 s G2，也不存在 `FULL_G2_TASK_PASS`。

## 7. G2 状态

```text
FORMAL_G2 = NOT_RUN
REASON = G1_D failed attitude/position/height before contact
```

`R2_STAGE4_G2_RESULTS.csv` 所有指标为 `NOT_RUN`，没有用 Stage 3 的旧值冒充 Stage 4。`stage4_g2.py` 已修正 `ACTUAL_NMPC_SOLVE_COUNT` 为实际求解计数器，并保留 `N_CONTACT=+x`、`i_c`、`M6` 估计器；脚本未执行。

## 8. 根因链

按证据排序：

1. **Stage 3 NMPC 预测没有机械臂反作用**：只用 `M_TOTAL` 和固定 `I_B`，INDI 却用 MuJoCo `M11/M12/M13/M22/M23`。
2. **Stage 3 接触法向符号错误**：`E_N=-x` 把墙反力方向写反，`fn_hat` 为负后被 `max(0,·)` 归零。
3. **Stage 3 `i_c` 保持段恒为 0.5**：接触前馈只有一半。
4. **Stage 3 `alpha_mpc` 取自 `f_deriv(x0,u0)`，不是最优预测轨迹**；NMPC 俯仰权重 0.5，可能选出使姿态误差增大的 `u0`。
5. **Stage 3 EE 参考不一致**：`p_ee_ref` 没乘 `R_ref`，`e_n` 没乘 `R(q)`，`p_ref` 还有 0.02 m 初始阶跃。
6. **Stage 4 一度重新引入 `a_des=(X1-X0)/DT` 的错误**：第一段用 `F[:,0]=f_meas`，把当前推力亏空当成向下加速度指令，造成 2 s 自由落体。已修为 `FD4(x0,u0,f_meas,...)`，G1-A 3 s 通过。
7. **Stage 4 完整 EE 仍不稳定**：参考修一致后，G1-C 仍在 2.06 s 分配不可行、2.55 s 姿态 12°、最终 117°。
8. **M6/M7 关节模型与 MuJoCo 不一致**：关节阶跃一步 1.82 rad，不能声称完整 7 自由度预测。

## 9. 最终判定

```text
PAPER_METHOD_ON_SELF_CONSISTENT_MODEL = NOT_VERIFIED
CONTACT_PHASE = NOT_ENTERED
FAILURE_PHASE = PRECONTACT / FREE_FLIGHT
PRIMARY_CLASS = CONTROLLER_INTEGRATION_ERROR
SECONDARY_CLASS = PREDICTION_MODEL_FIDELITY_LIMITED
```

这不是“力控制参数没调好”：接触从未在 Stage 4 被受控建立；失稳发生在无接触的自由飞行和悬停/横向跟踪阶段。按 Stage 4 止损规则，不能开展力控制调参，也不能用 `EE_COST_DISABLED` 宣称论文完整方法。

Stage 3 的全部模型、源码、结果和 SHA-256 未被修改；本文件末尾的 SHA 复核见下表。

## 10. SHA-256 复核

Stage 3 源码（与 Stage 3 记录逐字一致）：

```text
stage3_common.py        1841868D9D14BB450DDC98D07869372C8058F7D2AE505ABFB6B32B5B6805238C
stage3_nmpc.py          06F72AD2FB901715BDF402800D552795EE63A2D266C9D0D1D6F9C62BA0CCA1CC
stage3_closed_loop.py   2106B40562E71ED0559EC338F49F256C4119DE557724B00D505560F64B33E107
stage3_g2.py            2183CDC65DD72DA761CD4548AC198BA3C1322A116372D6C265CE7E9103C9030D
stage3_rotor_audit.py   B039C0EE53B12168B4BCF62D2533C052BA10EBCC7ACCBCD7EB7986E61ACBCBB3
stage3_g0_validation.py A6B4A530DFF2D527D12D60DB772B632A6730180A5E2FA39C2E249C3503F93E18
underactuated_arm_stage3.xml F3B5576D73E6DA780250AE6C262D5A6980C607733D432824DA2C0AB4CCAD87FD
```

Stage 4 新增/修改源码：

```text
stage4_nmpc.py                 9820BCCEDF5BAA95841224ACE0FCF044B07ABFDEE73ED934171C976B6FC11EB8
stage4_g1.py                   7FFC5D996222D6B1299B24C4629A92FA79A4E63D17B99557A26B87A9F62C3290
stage4_g2.py                   09AD66DA1F4E335E51E68A3C2B5F285CD3E44333914D7047617B8EB69BFEE8FB
stage4_multibody_validate_m6.py 8C6B5A8A7F6B6F90232ADAA024B046817B2C940468BEDA9EDB15CEFB30EDB819
stage4_residual_csv.py         331B02D8D6144A91D44BF4962FB9A0D02D8133787E5F125B5CD49CD803EF8107
stage4_ee_audit.py             F75E30F52E21CCE5C1097019C14B56BB4F47E14297DAEE2E8EF652F5D087FC41
stage4_estimator_tests.py      CACAE789722B6CAC16B9F1A44C759FA7313F8FF2ABA4410B795409B8D7D38CDC
stage4_diag_runner.py          90CF5C96062211815F00A6B2F3BD187FA38D300A0CD0C9D98F4C60CA0857E189
```

Stage 4 正式交付 SHA：

```text
R2_STAGE4_METRIC_CORRECTIONS.md        D5368E1519EB0C935265A43E7CFD3A40F03DC27E1B1EF67159F025B439F3D8C4
R2_STAGE4_PRECONTACT_TIMELINE.csv      1992D4AA67EF48E92F850F7F054A19702E322A14EB0F57A6FCBB56CD427AD82E
R2_STAGE4_NMPC_INDI_RESIDUALS.csv      6452502E5ABEC7F0404AAB16D861757C895E475BBE616A2BBF8C196DC01E850C
R2_STAGE4_ESTIMATOR_UNIT_TESTS.json    A7F5BA44882BFCDD0836B3F6E12E9B73759CBACAC38632147FA42BA4DC2CB1B1
R2_STAGE4_EE_COST_CAUSAL_AUDIT.md      97168C6C76C16C71A1AA9801C1FF5219E7E9D786CF0A02560C68868E1BC743C7
R2_STAGE4_MULTIBODY_PREDICTION.md      2F2E10DE1C55C32DFD1D08EFB5DDB38DEED33517F75F342BCAE0EC51A20B69D1
R2_STAGE4_G1_RESULTS.csv               09516996823A527BFFCDED1AC9FAB0CFFF04C863C1E7BF1097E473C42F294A4B
R2_STAGE4_G2_RESULTS.csv               2B49FF94494D777A785056FEA5A3ACA895499541B3B34EA74CA4614A30DA0774
```

Stage 4.1 审计（不修改 Stage 4 判定，仅补证）：

```text
R2_STAGE41_CONSISTENCY_AUDIT.md        6F4CDB839A2C16FCA6B0AF6355FA5A4D076C2EE70D25DE6212112AC008126681
```

`R2_STAGE4_G1_RESULTS.csv` 已按原始 PKL 重新序列化：`nmpc_solves` 为实际求解次数（G1-A/B=300、G1-C=400、G1-D=1000），`rotor_channel_saturation_samples` 为四旋翼通道饱和样本，不再是 500 Hz 日志样本数或求解次数。

