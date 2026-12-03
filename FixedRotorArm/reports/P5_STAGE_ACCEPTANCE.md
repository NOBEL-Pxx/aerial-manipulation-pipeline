# P5 阶段验收

## 验收结论

阶段产物已形成，但**不构成创新点完成**。`certified = false`。

| 项目 | 状态 | 说明 |
|---|---|---|
| P0 冻结 S2.2-I2E-T | 完成 | 25 个文件只读 SHA-256；旧结论与语义未改写 |
| P1 T4 最终轨迹审计 | 完成 | 只回放 561 状态；无新优化 |
| P2 固定桨距四旋翼 + 三关节抽象机械臂 MuJoCo 原型 | 完成（抽象级） | 7 输入；6DOF 基座；接触与惯性耦合；**不是 SO-ARM101** |
| P2 模型/动力学互验 | 通过（原型级） | 自由落体 2.5% 误差；混控秩 4 |
| P2 ROS 2 + Gazebo + PX4 原生基线 | **未完成** | 本机无 `ros2/gazebo/gz/px4/make/cmake` |
| P3 A/B/C/D 对照 | 完成（单种子 MuJoCo） | 24 次运行；六场景 |
| P4 可检验假设 | 已登记 | 未做耦合强度/多 seed 验证 |
| P6 Gate 1 物理模型 | 通过 | 前向—逆向、时间步、关节反作用、接触敏感度；`reports/P6_GATE1_PHYSICS.md` |
| P6 Gate 2 控制/接触基准 | 通过 | B/C 米级漂移修复；A/B/C 安全接触正例；`reports/P6_GATE2_CONTROL.md` |
| P6 Gate 3 可重复现象 | **不通过** | 3 Hz 失败带可重复，但 A/B/C/D 全失败，无成功基线对照；`reports/P6_GATE3_SCAN.md` |
| P5 创新点声明 | **不声明** | 无正面新方法实验；Gate 3 未授权新算法 |

## 已交付

- `s2_2_closeout/S2_2I2E_T_FREEZE.json`
- `s2_2_closeout/S2_2I2E_T_FREEZE_SHA256.csv`
- `s2_2_closeout/S2_2I2E_T_CLOSEOUT.md`
- `reports/S2_2I2E_T4_EXPLAINABILITY.json`
- `reports/S2_2I2E_T4_BEST_WINDOW.csv`
- `reports/S2_2I2E_T4_EXPLAINABILITY.md`
- `models/fra_model.xml`
- `reports/P2_MODEL_VERIFICATION.json`
- `reports/P2_MODEL_VERIFICATION.md`
- `reports/PX4_BRIDGE_CONTRACT.md`
- `reports/P3_MATRIX.json`
- `reports/P3_MATRIX.csv`
- `reports/P3_CONTROLLER_COMPARISON.md`
- `reports/P4_TESTABLE_HYPOTHESIS.md`
- `reports/P5_STAGE_ACCEPTANCE.json`
- `reports/P6_GATE1_PHYSICS.json`
- `reports/P6_GATE1_PHYSICS.md`
- `reports/P6_GATE2_CONTROL.json`
- `reports/P6_GATE2_CONTROL.md`
- `reports/P6_GATE3_SCAN.json`
- `reports/P6_GATE3_SCAN.md`
- `reports/P6_STAGE_ACCEPTANCE.json`
- `reports/P6_STAGE_ACCEPTANCE.md`

## P3 计数

| 控制器 | 非接触任务成功 | 接触任务成功 | 接触安全通过 |
|---|---:|---:|---:|
| A | 2/4 | 2/2 | 0/2 |
| B | 2/4 | 2/2 | 0/2 |
| C | 2/4 | 2/2 | 0/2 |
| D | 1/4 | 0/2 | 0/2 |

A/B/C 的接触“任务成功”是末端位置达成，但同时有约 `4.5–5.0 mm` 墙面穿透和约 `100–113 N` 峰值接触力；安全不通过，不能算作受控接触成功。

## 边界说明

- 不把旧 S2.2 的 `11/11` 理想成功率迁移成新构型的成功率；新构型当前没有可迁移的成功率。
- 不把 98.08% 归一化违反量下降当作任务完成率；`task_completion_rate = null`。
- 不把 12/20 维局部优化失败当作物理不可行证明。
- 不把 MuJoCo 的 A 模式称为 PX4 原生结果；`PX4_NATIVE_BASELINE = false`。
- 不预设全身 MPC 一定优于 PX4；D 只是关节逆动力学原型。
- P3 是单种子 5 s 运行；B/C 快速运动在 Gate 2 修复后最大基座偏离约 `100.5 mm`/`95.2 mm`，但任务失败且饱和，不能当作通过。
- P6 Gate 3 的 3 Hz 失败带中 A/B/C/D 全部任务失败，且 A/B/C 含米级数值漂移；不能把该失败带当作“解耦控制独有缺口”或物理不可行证明。

## 下一阶段必须先解决

1. 安装或切换到具备 ROS 2、Gazebo、PX4 的环境，完成原生 SITL 基准。
2. 修复 A/B/C 的接触接近策略与数值发散；当前峰值约 `100–113 N` 不能称为受控接触，Gate 3 的高频失败带也含数值成分。
3. 按 P4 预注册做随机种子、质心偏移、目标穿透和接触速度的完整扫描；P6 Gate 3 只覆盖三个确定性相位，不足以替代多 seed。
4. 只有出现“某个成熟基线在失败带内仍保持任务成功、而解耦基线系统性失败”的配对证据，且新方法在同预算下通过留出验证，才提出创新点声明；当前 Gate 3 不通过，不授权新算法。
