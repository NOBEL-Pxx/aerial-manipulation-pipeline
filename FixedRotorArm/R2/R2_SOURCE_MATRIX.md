# R2 源码矩阵（Stage 1）

日期：2026-11-28  
原则：每个被运行或准备运行的源码都必须能定位到 commit、依赖版本、许可证状态和当前证据等级。**没有 commit 或没有许可证的条目，不得升级为可发表基线。**

## 1. 主表

| ID | 对象 | 角色 | 位置 | 版本 / commit | 许可证 | 当前证据状态 |
|---|---|---|---|---|---|---|
| S1 | PAC 作者仓库 | 全驱动六旋翼接触控制原生实现 | `pac_official/source`；WSL `/root/r2/pac` | `0794c77f0799fb21c70391e8d89a868598b4495b` | **无 LICENSE 文件** | `OFFICIAL_AUTHOR_REPO_CODE_RUN`；L1/L2 通过，L3 未达 |
| S2 | PAC 论文 | 方法定义与论文实验口径 | `https://ayhamalharbat.github.io/publication/2025-4-ral/2025-4-RAL.pdf` | IEEE RA-L 2025，29,604 tokens 已全文读取 | 论文版权归 IEEE/作者 | 仅用于方法核对；`PAPER_EXPERIMENT_REPRODUCED = NO` |
| S3 | CA-NMPC + INDI 论文 | 欠驱动四旋翼接触强基线 | `https://arxiv.org/abs/2609.11661` | arXiv:2609.11661，2026-09-10，8 页 | arXiv 预印本 | 仅书目核查；源码/补充材料未审计；`NOT_STARTED` |
| S4 | AM-Planner | 全身规划基线 | `https://github.com/SYSU-HILAB/am-planner` | 本地 P9/P11 checkout；R2 未重新取 SHA | 未重新核对 | 既往构建与部分运行保留；R2 收口未完成 |
| S5 | nmpc_px4_ros2 | 四旋翼 NMPC + ROS 2/PX4 工程参考 | `https://github.com/kousheekc/nmpc_px4_ros2` | 未审计 | 未审计 | `NOT_AUDITED`，不是接触控制方法 |
| S6 | Sarax | 带机械臂平台级仿真参考 | `https://github.com/SaxionMechatronics/sarax` | 未审计 | 未审计 | `NOT_AUDITED`，旧版 PX4 分支，不得与 AM 环境混装 |
| S7 | FRA / P9–P11 既往工作 | 被暂停的原创路线 | 本地 `reports/` | 见 `P8_FROZEN_MANIFEST` / `P9_V2_ACCEPTANCE` | 本项目内部 | `NOT_PROVEN`；R2 不作为成熟基线 |

## 2. PAC 源码固定信息

| 项 | 值 |
|---|---|
| 仓库 | `SaxionMechatronics/predictive-admittance-control-standalone` |
| HEAD | `0794c77f0799fb21c70391e8d89a868598b4495b` |
| commit 时间 | 2026-01-04T13:08:52+01:00 |
| commit message | `update readme` |
| 工作树 | 主仓库、acados、BLASFEO、HPIPM 均干净 |
| 主入口 | `pac_standalone.py` |
| 主入口 SHA-256 | `d2becf4cbc8ced7913b89fc4d65fdd6cbf3e83c4e051e71dffed1ee7b0e4faa3` |
| 主入口字节数 | 79,304（LF） |
| README SHA-256 | `d32be80943bd31668de8a01cf77765b1c12c9dc5c2f9ed26a921dca2ff549ce2` |
| SETUP SHA-256 | `54347d88b3515f0d2499f329408293ef768cf9bcb1f1f30910082623efaa4044` |
| pixi.toml SHA-256 | `56b3548977e196bcb796ef3ff457e0a4724b6168715146d55039115ee401ffb8` |
| Fiberthex XML SHA-256 | `ea4e087efb3bde6c24fb0c5400cc7e0ee9626547ba3d7ce55c8cdfd929129a74` |
| wall.xml SHA-256 | `19c3248d51c7d4ab3216e3e994481f324863a6d0d9429eb9ee1c551543990e13` |
| trajectory tracking 参考脚本 SHA-256 | `282a1e2a4e17e4c51d8529075d3e5b9c7523e30f89e66306af0870a9d01af144` |

子模块：

| 子模块 | commit | 用途 | 许可 |
|---|---|---|---|
| acados | `0aff8c2dc26f00136e006408a30b224fb53a0617` | NMPC 求解器 | 2-Clause BSD（仓库内已核） |
| BLASFEO | `75078e2b6153d1c8bc5329e83a82d4d4d3eefd76` | acados 线性代数后端 | 上游许可，R2 未逐条复核 |
| HPIPM | `57c5dba41909787ea5460aebf7fa03f384f871be` | acados QP 后端 | 上游许可，R2 未逐条复核 |

## 3. 运行环境

| 项 | 值 |
|---|---|
| 宿主 | Windows 10/11，`CHINAMI-5SLNBJH`，PowerShell 7.6.4 |
| 执行环境 | WSL2 `am-repro-2004`，Ubuntu 20.04.5 LTS |
| kernel | `6.18.58.1-microsoft-standard-WSL2` |
| CPU / RAM | 32 核 / 31 GiB |
| 包管理 | micromamba 2.10.0，`/root/r2/env` |
| Python | 3.12.16 |
| NumPy / SciPy | 2.2.6 / 1.18.1 |
| CasADi | 3.7.2 |
| MuJoCo | 3.3.7 |
| acados_template | 0.5.1 |
| Matplotlib / SciencePlots | 3.11.2 / 2.2.2 |
| imageio / PyOpenGL | 2.38.2 / 3.1.10 |
| gcc / cmake | 9.4 / 3.16.3 |
| 官方 pixi 平台 | `linux-64`、`osx-64`、`osx-arm64`；无 Windows |
| 官方 cmake 要求 | `>=3.20`；实际 3.16.3，属环境偏差 |

环境偏差不影响控制器方程，但会影响“按官方一键安装”的严格性。所有偏差记录在 `environment/ENVIRONMENT_AUDIT.md`。

## 4. 证据能力矩阵

| 来源 | 可以运行？ | 可以声称论文复现？ | 可以声称独立实现？ | 可以迁移？ |
|---|---|---|---|---|
| S1 PAC 仓库 | **是**，已有 2 次完整运行 | **否**，参数/场景/求解器均不同 | 否，这是作者仓库 | **未授权**，L3 未过 |
| S2 PAC 论文 | 不适用 | 否，尚无同参数实验 | 不适用 | 不适用 |
| S3 CA-NMPC | 尚未 | 否 | 尚未 | 尚未 |
| S4 AM-Planner | 既往可以 | 仅 Table I 独立重建，非定量复现 | 部分 | 仅规划接口，未接触 |
| S5 PX4 NMPC | 未审计 | 否 | 否 | 否 |
| S6 Sarax | 未审计 | 否 | 否 | 否 |
| S7 FRA | 既往可以 | 否 | 是（但未证明） | 不适用 |

## 5. 当前允许的对外表述

可以说：

- “我们在作者维护的 PAC 开源实现上，于原始全驱动六旋翼模型上完成了一次 15 s 的接触—保持—撤离闭环，并在第二次独立进程中逐位复现。”
- “PAC 的导纳状态确实进入了 NMPC 预测模型，接触力确实进入导纳动力学。”
- “该实现与论文实验在机器人参数、预测时域、权重、阻抗、求解器和场景上均不同，因此不构成论文定量复现。”

不可以说：

- “我们复现了 PAC 论文的墙面实验。”
- “PAC 在 10 N / 15° 下成功，因此 FRA 四旋翼也能做到。”
- “PAC 优于 SoTA，因为我们的接触力更平稳。”
- “代码许可证没问题，可以直接开源或投稿。”

## 6. 许可证风险

S1 主仓库没有 `LICENSE`、`COPYING` 或 `NOTICE`。公开可读不等于授权再分发、修改后发布或用于可发表成果。当前只允许本地研究使用；在论文、开源仓库或任何再分发前，必须取得作者书面许可，或替换为许可证明确的实现。

S2 论文版权不属于本项目；引用图表需按 IEEE 规则处理。

S3 是 arXiv 预印本，正式版本与补充材料尚未核对；在复现前必须确认版本差异。

## 7. 待补

- S4 AM-Planner 的精确 commit、子模块和构建 SHA 需要在 R2.3 重新冻结。
- S3 的官方代码/补充材料需要一次正式检索；若无，转 `PAPER_INSPIRED_INDEPENDENT_REIMPLEMENTATION`。
- S5/S6 只做源码与依赖可运行性审查，不进入接触主线。
- 本矩阵不替代 `sha256_manifest.csv`；后者已于 2026-11-28 按 R2 根目录重算，覆盖 64 个交付文件，排除 `.git`、`3rd_party`、`c_generated_code` 与清单自身。子模块 commit 以本矩阵第 2 节为准。
