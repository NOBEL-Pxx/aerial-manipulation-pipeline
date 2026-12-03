# P13.5 恢复与撤离必要条件

| 候选 | 接触结束 s | 剩余 s | 结束 COM 速度 | 结束姿态° | 撤离后姿态 max° | 无接触 | 恢复检查 |
|---|---:|---:|---:|---:|---:|---|---|
| C8_pen0.10 | 3.788 | 0.413 | 0.098 | 11.782 | 11.687060266537493 | True | RECOVERY_CHECKS_PASS |
| C8_pen0.20 | 3.797 | 0.403 | 0.168 | 18.547 | 18.38229004173609 | True | RECOVERY_CHECKS_FAIL |
| C8_pen0.30 | 3.797 | 0.403 | 0.168 | 18.547 | 18.38229004173609 | True | RECOVERY_CHECKS_FAIL |
| C8_gain0.3 | 3.788 | 0.413 | 0.073 | 7.068 | 7.002118558968197 | True | RECOVERY_CHECKS_PASS |
| C8_gain0.5 | 3.792 | 0.408 | 0.103 | 10.888 | 10.790212162499694 | True | RECOVERY_CHECKS_PASS |
| C8_gain0.8 | 3.797 | 0.403 | 0.147 | 16.261 | 16.11519565785779 | True | RECOVERY_CHECKS_FAIL |
| B8_current | 4.197 | 0.003 | 0.023 | 11.851 | nan | True | RECOVERY_CHECKS_FAIL |
| A8_position | 3.667 | 0.533 | 0.008 | 0.789 | 0.7840583723888125 | True | RECOVERY_CHECKS_PASS |
| C9_default | 3.800 | 0.400 | 0.176 | 19.400 | 19.228972152980663 | True | RECOVERY_CHECKS_FAIL |
| C10_default | 3.800 | 0.400 | 0.179 | 19.934 | 19.760362839599235 | True | RECOVERY_CHECKS_FAIL |
| C11_default | 3.803 | 0.397 | 0.179 | 19.997 | 19.82401934721608 | True | RECOVERY_CHECKS_FAIL |
| C12_default | 3.803 | 0.397 | 0.179 | 20.083 | 19.911027807832706 | True | RECOVERY_CHECKS_FAIL |
| C8_qoff_+0.01 | 3.797 | 0.403 | 0.168 | 18.540 | 18.375696214506316 | True | RECOVERY_CHECKS_FAIL |
| C8_qoff_-0.01 | 3.797 | 0.403 | 0.168 | 18.548 | 18.383308960775487 | True | RECOVERY_CHECKS_FAIL |

## 结论

- 没有任何候选同时通过全部恢复/撤离检查并完成完整任务；`safe_recovery_witness_found=false`。
- 短时达到较高力不等于可安全撤离：接触结束速度、姿态余量、关节制动和 0.20 s 无接触必须同时满足。
- 本检查只给出必要指标和日志可见的裕度，没有独立的执行器制动实验，不能把扭矩未饱和当作停止距离证明。