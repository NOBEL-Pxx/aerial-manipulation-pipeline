# P7 阶段验收

**状态**：`EVIDENCE_COMPLETE_NO_ALGORITHM_AUTHORIZATION`
**认证**：`certified=false`
**原生基线**：`PX4_NATIVE_BASELINE=false`
**控制器**：`new_controller_added=false`
**创新声明**：`innovation_claimed=false`
**P6 历史**：`P6_history_modified=false`

## 结论

P7.0–P7.6 的机器可读证据与人类可读报告已生成；但 PX4/Gazebo 原生 SITL 尚未完成，因此不能授权新算法设计，也不能把 MuJoCo 结果当作原生基线。

| 项目 | 结果 |
|---|---|
| Gate 1 有符号收敛阶 | 约 1.10–1.58，非干净二阶 |
| Gate 3 拆分 | 现象重复性/机理可解释性/任务与算法可区分性均为 PARTIAL |
| P7.1 条件 | 5 个；3 个必要条件违反（C3/C4/C5）；20 次实际运行中仅 3 次任务成功（均在 C1） |
| P7.2 步长 | 4 档；A .80 kg 四档均约 19.5–19.7 m；C .55 kg 18.97→14.94 m；A .65 kg 9.98→1.11 m |
| P7.3 C2 | full 18.97 m；no_ff 0.61 m；no_ff_limit 0.19 m；全配置任务失败；公共增益未变 |
| P7.4 状态 | C1 `FEASIBLE_WITNESS_FOUND`；C2 `NO_WITNESS_FOUND`；C3/C4/C5 `REFERENCE_CONSTRAINT_VIOLATION` |
| P7.4 回放 | C2/A 逐控制步位置差 `0.0 m` |
| P7.5 计数 | `SAFE_EFFECTIVE_OPERATION=14`；`SAFE_BUT_NO_EFFECTIVE_OPERATION=12`；`UNSAFE_CONTACT=10` |
| P7.6 四项条件 | `all_four_met=false` |
| 新算法设计授权 | **否** |
| 探索性开发 | 允许 |
| 性能/理论声明 | 禁止 |

## 六项交付对应文件

1. 高频任务可实现性报告 → `reports/P7_REPORT.md` 第 P7.1 节；原始数据 `reports/P7_REFERENCE_REALIZABILITY.json`。
2. 控制器失效事件链 → `reports/P7_REPORT.md` 第 P7.2 节；原始数据 `reports/P7_NUMERICAL_ATTRIBUTION.json` 与 `reports/P7_2_*.csv`。
3. 补偿器公平消融 → `reports/P7_REPORT.md` 第 P7.3 节；原始数据 `reports/P7_COMPENSATION_ABLATION.json`。
4. 边界工况可行性分析 → `reports/P7_REPORT.md` 第 P7.4 节；原始数据 `reports/P7_FEASIBILITY_EVIDENCE.json`。
5. 接触安全与实际操作能力分离报告 → `reports/P7_REPORT.md` 第 P7.5 节；原始数据 `reports/P7_CONTACT_SEPARATION.json`。
6. 修订后的科学问题与下一阶段验收判据 → `reports/P7_REPORT.md` 第 P7.6 节；原始数据 `reports/P7_SCIENTIFIC_DECISION.json`。

## 不得越过的边界

- 只有 C3/C4/C5 的“当前参考违反必要条件”可称为该参考不可实现；不能外推到其他轨迹。
- C2 只有 `NO_WITNESS_FOUND`，不是 `PROVEN_INFEASIBLE_UNDER_ASSUMPTIONS`。
- P7.5 的 `≥5 N / ≥0.20 s` 是本轮分析阈值，不是硬件标定值。
- 所有 P7 结果来自 MuJoCo 原型；PX4/Gazebo 原生 SITL 尚未构建完成。
