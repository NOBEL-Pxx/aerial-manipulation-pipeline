# P11.2 独立旋翼力学互验

**结论：通过。两条施力路径在相同状态下给出相同的广义力和前向加速度；这不是比较同一套 `A_MIX` 的两份输出。**

## 1. 两条路径

- **路径 A：**沿用现有控制器，在 base body origin 施加聚合的 `xfrc_applied` 世界系合力/合力矩。
- **路径 B：**按真实 `ROTOR_POS` 的四个旋翼位置，分别以世界系力调用 `mujoco.mj_applyFT`，并单独施加 `DRAG_K*ROTOR_SPIN*T` 反扭矩，累加到 `qfrc_applied`；再比较同状态下的前向动力学 `qacc`。

## 2. 测试覆盖

共 36 组：

- 4 个单旋翼；
- 全旋翼多种推力模式；
- level、arm_pose_1、arm_pose_2、tilted 姿态；
- 不同臂姿态下的单旋翼；
- 机械臂静止及不同姿态。

## 3. 结果

| 指标 | 值 |
|---|---:|
| `n_tests` | 36 |
| `max_qacc_abs_diff` | 5.684341886080802e-14 |
| `max_qfrc_abs_diff` | 8.881784197001252e-16 |
| `max_direct_moment_abs_err_Nm` | 0.0 |
| `mixer_geometry_abs_err` | 0.0 |
| `independent_mechanics_pass` | true |

几何核查：

- A_MIX 与由真实旋翼位置重建的几何矩阵逐项一致；
- 每个旋翼的力臂相对 base origin 和相对整机系统 COM 都已分别记录；
- 机器人质量 2.15 kg（wall body 的 7.92 kg 已排除）；
- base body 的 `ipos=[0,0,0]`，但整机系统 COM 相对 base origin 的偏移范数为 0.05521199127481286 m（level 姿态）。报告没有把 base body origin 当作整机 COM。

未发现旋翼力臂或机体系—世界系转换错误，因此本阶段没有创建新的模型版本；原模型 `fra_model.xml` 的上述结果仍只在该模型版本下成立。

## 4. 边界

该互验覆盖：

- 旋翼静态几何与力臂；
- 机体系到世界系转换；
- 旋翼反扭矩；
- 四点独立施力后的净力和净力矩；
- 相同状态下的广义力与前向加速度。

不覆盖：

- 电机一阶滞后与转速动态；
- 接触模型；
- 真实硬件标定；
- PX4 原生飞控。

**产物：** `reports/P11_2_ROTOR_MECHANICS.json`、`src/p11_2_rotor_mechanics.py`。
