# R2 Stage 4.2：小幅横向运动符号独立审计（复核修订）

## 修订说明

原版本把 50 ms 末的负 `p_y` 直接判定为 `LATERAL_SIGN_MAPPING=INVERTED`。复核后撤回该结论：净位移的负号来自早期基座—质心滚转反作用造成的瞬态，不是 NMPC 横向参考的稳态方向。正确状态是 `LATERAL_SIGN_MAPPING=NOT_ESTABLISHED`。

## 范围

- 模型：`underactuated_arm_stage4_nowall.xml`，无墙、无接触。
- 初始：`p=[0,0,1] m`、水平姿态、`eta=-90°`、`v=0`、`omega=0`。
- 关节固定在 -90°，末端 `eta=-1.5707962 rad`。
- 横向参考：`p_ref=[0,+0.10,1]` 与 `p_ref=[0,-0.10,1]`，各跑 50 ms、500 Hz INDI。
- 不修改权重，不进入 G1-B 正式 3 s。

## 原始曲线：正参考

| 时间 (s) | `a_world_y` (m/s²) | `v_y` (m/s) | `p_y` (m) | `alpha_world_x` (rad/s²) |
|---|---:|---:|---:|---:|
| `0.002` | `-3.1208e-4` | `-3.1208e-7` | `-3.1208e-10` | `-0.1230` |
| `0.020` | `-4.2915e-3` | `-5.0105e-5` | `-3.7167e-7` | `-2.2289` |
| `0.030` | `-3.4772e-3` | `-9.1157e-5` | `-1.1064e-6` | `-3.2808` |
| `0.040` | `+1.1359e-3` | `-1.0419e-4` | `-2.1293e-6` | `-4.1720` |
| `0.050` | `+1.0677e-2` | `-4.4837e-5` | `-2.9256e-6` | `-4.8503` |

`-0.10 m` 参考逐项反号：`a_world_y` 在 `0.002 s` 为 `+3.1208e-4`，在 `0.050 s` 为 `-1.0677e-2`；`p_y` 末值 `+2.9256e-6 m`。

## 判定

- 正 `y` 参考下，NMPC 输出 `alpha_des_x=-6.0719 rad/s²`、`a_des_y=+0.0107435 m/s²`。
- 按标准 `R_x(\phi)e_z`，负滚转使推力产生 `+y` 分量；NMPC 的“正 `y` 参考 → 负滚转”并非天然错误。
- 实际 `a_world_y` 前 30 ms 为负，是基座原点相对整机质心的滚转反作用占主导；约 `0.04 s` 后转正，`0.05 s` 达到 `+0.0106765 m/s²`，与 NMPC 的 `a_des_y=+0.0107435` 同号。口径上，前者是末时刻瞬时值，后者是 50 ms 区间平均值，只能比较方向，不能据此算出约 0.6% 的精度误差。
- 50 ms 末 `p_y` 仍为负，只说明早期负向加速度尚未被抵消；不能据此判断稳态方向。
- `alpha_des_x`、`tau_cmd_x`、`omega_x` 三者同号，INDI 没有把滚转力矩写反。

模型核对：`eta=-90°` 时整机质心相对基座原点的 `z` 偏移为 `+2.47585 mm`（`subtree mass=0.828 kg`）。开环首步 `alpha_inst_x=-0.1655 rad/s²` 时 `h·alpha_x≈-4.10e-4 m/s²`，实际开环 `a_y=-4.20e-4 m/s²`；P3 首步 `alpha_world_x=-0.1230` 时 `h·alpha_x≈-3.05e-4 m/s²`，实际 P3 `a_world_y=-3.12e-4 m/s²`。两个量级都对得上，支持“质心—基座不重合”的瞬态解释，但仍需按 P43-B 用真实刚体位置、基座坐标定义和广义速度逐项核验。

## 结论

`LATERAL_SIGN_MAPPING=NOT_ESTABLISHED`

`NMPC_BASE_LATERAL_DYNAMICS=NOT_VERIFIED`

`INDI_ROLL_TORQUE_SIGN=CONSISTENT_WITH_NMPC`

`LATERAL_SIGN_FIX=PROHIBITED_UNTIL_P43_B_C`

不能用净位移负号把 NMPC 横向参考或滚转指令乘以 `-1`。

## 数据

- `R2_STAGE42_LATERAL_50MS_+0.10.csv`
- `R2_STAGE42_LATERAL_50MS_-0.10.csv`
- `R2_STAGE42_LATERAL_SUMMARY_+0.10.json`
- `R2_STAGE42_LATERAL_SUMMARY_-0.10.json`
