# S2.2-I2E-T 收口冻结说明

## 状态

S2.2-I2E-T 已冻结，旧实验、JSON、CSV、优化轨迹和验收状态均未改写。冻结清单位于 `s2_2_closeout/S2_2I2E_T_FREEZE.json`，文件哈希位于 `s2_2_closeout/S2_2I2E_T_FREEZE_SHA256.csv`。

- `source_artifact_count = 25`
- 冻结方式：只读 SHA-256；没有打开源文件写入
- 复核：25/25 个源文件当前哈希仍与冻结记录一致；缺失 0，改变 0
- `certified = false`

## 正式结论

| 标志 | 值 |
|---|---|
| `SAFE_TASK_PROGRESS` | `true` |
| `INDEPENDENT_RESTORATION` | `false` |
| `NEW_DYNAMIC_WITNESS` | `false` |
| `certified` | `false` |
| `legacy_task_pass` | `false` |
| `terminal_dwell_pass` | `false` |
| `continuous_dwell_certified` | `false` |
| `replay_executed` | `true` |
| `replay_predicates_pass` | `false` |

## 语义护栏

- 归一化任务违反量从初始值下降到 `0.9808`，即 `98.08%`；该数值**不是任务完成率**。
- `task_completion_rate = null`。I2E-T 没有授权任何任务完成率数值。
- `12/20` 维局部参数子空间优化失败，**不是**物理不可行证明；失败范围仅限当前局部参数子空间。
- 阶段 1 依赖 A+C1 安全过滤器，不是冷启动独立恢复。
- 本冻结不改变旧报告中的任何结论或措辞。

## 文件

- `s2_2_closeout/S2_2I2E_T_FREEZE.json`
- `s2_2_closeout/S2_2I2E_T_FREEZE_SHA256.csv`
- 旧正式报告仍为 `CARO_Synthesis/S2_2I2E_T_DEV_REPORT.md`
