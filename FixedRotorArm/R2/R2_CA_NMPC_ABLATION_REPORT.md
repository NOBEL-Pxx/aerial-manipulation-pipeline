# R2 CA-NMPC 消融报告

日期：2026-11-28  
状态：**NO_ABLATION_RUN**  
原因：CA-NMPC 的 NMPC 与 INDI 尚未实现；G0 只到 `G0_ADVANCED_PARTIAL`（质量/质心、悬停配平、旋翼执行器阶跃/饱和、自由-base 关节反作用、关节 Eq (6)、墙面软接触），没有可公平比较的控制器。

## 1. 论文定义的对照

论文 Table II / Section IV 给出以下对照：

| 变体 | 定义 | 本阶段状态 |
|---|---|---|
| CA-NMPC-CINDI | 完整接触感知 NMPC + 位置 INDI + 姿态 INDI | `NOT_IMPLEMENTED` |
| CA-NMPC-ATT-INDI | 去掉位置 INDI，只保留姿态 INDI | `NOT_IMPLEMENTED` |
| CA-NMPC | 无 INDI，NMPC 直接给出执行器指令 | `NOT_IMPLEMENTED` |
| CA-NMPC-SOTA | 论文 [5] 的 SoTA 重实现 | `NO_PUBLIC_CODE` / `NOT_IMPLEMENTED` |
| HIC | 论文 [16] 的混合阻抗控制重实现 | `NO_PUBLIC_CODE` / `NOT_IMPLEMENTED` |

论文报告的关键定性结论（只作为论文陈述，不是本阶段实测）：

- CA-NMPC 单独在滑移时 crash；
- CA-NMPC-ATT-INDI 与 CINDI 都能完成接触任务；
- CINDI 的面内位置误差更小；
- 5 m/s 风扰下 CINDI 峰值误差 11 cm，ATT-INDI 20 cm。

这些数字不能写进本阶段的“实测结果”，因为本阶段没有运行。

## 2. 公平消融协议（预登记）

如果后续实现控制器，G5 必须满足：

1. 同一机器人模型、同一质量/惯量/几何、同一接触参数。
2. 同一状态估计器、同一噪声种子、同一初始条件。
3. 同一参考轨迹、同一接触力设定值、同一墙面。
4. 同一 NMPC 时域、步长、求解器容差、最大迭代。
5. 同一 INDI 采样率与滤波器；去掉 INDI 的变体不得重新调 NMPC 权重来补偿。
6. 同一执行器限幅与推力速率限幅。
7. 每个变体至少两次确定性重复；两次一致只证明确定性，不证明鲁棒性。
8. 指标统一：接触法向力 RMSE（仅 `i_c>0.5`）、面内末端位置 RMSE、姿态 RMSE、执行器越界次数、求解器失败次数。
9. 任何变体失败必须保留失败日志，不得删除后只报成功变体。

## 3. 当前可用的非 CA 对照

PAC 分支有一个全驱动参考，但它不是 CA-NMPC 的公平对照：

- PAC 是六旋翼全驱动 + 阻抗控制；
- PAC 论文参数分支只跑 4 N 自由飞行，没有接触；
- PAC 的 SoTA 级联导纳没有公开实现；
- 因此 PAC 只能作为“全驱动参考”，不能替代 CA-NMPC 的欠驱动消融。

## 4. 结论

- `R2_CA_NMPC_ABLATION = NOT_RUN`。
- 没有任何 CA-NMPC 实测数字可以填进 Table II 式对照。
- 在 G1/G2/G3 逐级通过前，不启动 G5；否则只是在没有模型和控制器的情况下比较空壳。
