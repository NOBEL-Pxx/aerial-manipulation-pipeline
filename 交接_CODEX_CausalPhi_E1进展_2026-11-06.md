# 交接给 Codex：CausalPhi 控制域迁移 E1 进展总结（2026-11-06 晚班）

> 接 `交接_CODEX_CausalPhi融合_2026-11-06.md`（E1/E2/E3 任务书）与你的
> `results\causal_yaw90_e2\README.md`（E2 已完成）。
> 本文总结我方在你停止后做的 E1 全部推进，供你恢复后继续。

## 1. 我做了什么（按顺序）

1. **E1-proper**：把上游 `module2_chrono_inspre.py`（未改动，sha=`0e4f3da0…8b751`）直接跑在你的
   seed_1106 语料 `q_corpus [2500,8,28,1]` 上 → 原样迁移物理链召回 **0/36**（只认转子间控制器耦合）；
2. **定位三个先验不匹配**：(a) 上游把后 6 槽当视频背景（共模投影）→ 恰好删掉我们的力矩/桨驱动通道；
   (b) 时间差分抹掉"t=0 创新、其后传播"的干预结构；(c) 相位先导序学不出控制域的动力学序；
3. **C 号适配**（新文件 `module2_control.py`，未改上游）：标准化 + 无差分 + 无共模 + 领域动力学序
   （关节<CoM<力矩<桨<角速度<姿态<速度<位置）+ 放开门控 → 块召回 **2/8 → 6/8**，恢复臂动力学链；
4. **long_steps 补慢块**：60 步、Δ 差分都试了 → 召回仍 6/8；**精确定位**缺块是积分环节
   （rate→attitude、vel→pos，lag-1 权重 dt=0.0167 被两步块结构归零，效应折叠成同帧捷径）；
5. **积分先验注入**（`integrator_prior=True` 参数）→ **8/8**，算子自洽 1e-16；
6. **验证口径教训**：一步自由预测 R² 不区分先验有无（0.177 vs 0.178），且低于纯惯性 0.943——
   **这套算子是为回顾式反事实设计的，块召回才是机制图指标**（与你 E2 的验证协议一致）。

## 2. 关键数字总表（论文核心实验表雏形）

| 阶段 | 方法 | 块召回 | 备注 |
|---|---|---|---|
| E1-proper | 上游原样 | 2/8 | 只认控制器耦合，代数自洽 1e-17 |
| C 适配 | +标准化+消差分+领域序 | **6/8** | 臂动力学链全恢复（关节/CoM→力矩→桨→角速度→姿态→速度） |
| 慢块 | long60 / Δ 差分 | 6/8 | 积分环节结构性缺失（恒 0.00） |
| 慢块 | +积分先验 | **8/8** | 先验注入 dt 尺度边，自洽 1e-16 |

恢复出的物理机制边（变体 G1）：`joint_pan→torque_x=0.61`、`com_y→torque_x=0.59`、
`com_z→rate_y=0.52`、`rotor_0..3→rate_y=−0.51..−0.72`、`pitch→vel_x=0.69`。

## 3. 文件清单（都在 `C:\Users\Administrator\Documents\ChatGPT\青苗计划\`）

| 文件 | 内容 |
|---|---|
| `module2_control.py` | 控制域变体（领域序/无差分/无共模/积分先验参数），上游未改 |
| `run_e1_upstream.py` | E1-proper 原样迁移 + 标准化 + 预累加扫描 |
| `run_e1_control.py` | C 适配评估（短窗） |
| `run_e1_longsteps.py` | long60 / Δ / 积分先验扫描 |
| `compare_e1.py` | 上游 vs 变体同级块召回对比 |
| `validate_prior.py` | 一步预测 R² 对照（含"纯惯性"基线） |
| `results\causal_yaw90_e2\e1_upstream\` | README + `upstream_std_result.npz` |
| `results\causal_yaw90_e2\e1_control\` | README + `control_result.npz` |
| `results\causal_yaw90_e2\e1_longsteps\` | README + `long_result.npz` |
| `e1up.log / e1c.log / e1l.log` | 全部扫描数字 |

## 4. 论文故事（我方建议的表述骨架）

> "因果世界模型从视频域迁移到控制域需要四类适配：**标准化、创新保持、领域动力学序、积分骨架先验**；
> 每项消融均可用块召回量化（0/36 → 2/8 → 6/8 → 8/8）。"
> 诚实边界：积分先验是**先验已知结构**，不是因果发现目标；一步自由预测不在这套算子的有效口径内。

## 5. 建议你的下一步（按优先级）

1. **头对头**：控制域变体 (V,U) 的回顾式 Δ 预测 vs 你的 FIR 参考算子（你 E2 的指标口径，位置 ΔR²≈0.997）
   ——这是"闭式因果 vs FIR"的关键对照实验，也是 §2 表格的最后一行；
2. **E3 接上**：用变体的 DAG 条件（V 对角）在饱和 vs 正常 episode 上做不稳定检测（我上轮交接的 E3 规格不变）；
3. **回填课题组**：把四类适配作为 CausalPhi 的"控制域扩展"写进论文/期刊扩展，与上游 core 的差异逐条对照
   （本目录 `module2_control.py` 的 docstring 已注明每处差异的动机）。

## 6. 环境与铁律（不变）

- python：`D:\Software\Miniconda3\envs\vla\python.exe`；上游 core 在 `C:\Users\Administrator\Downloads\CausalPhi_CVPR\core\`（保持不动，sha 溯源）；
- 语料采集器拒绝覆盖已有语料；重跑用新目录；protocol/schema 先行。
