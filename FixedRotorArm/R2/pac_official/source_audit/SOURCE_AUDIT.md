# R2 PAC 源码审计（Stage 1）

日期：2026-11-28  
审计对象：`predictive-admittance-control-standalone`  
本地路径：`C:\Users\Administrator\Documents\ChatGPT\青苗计划\FixedRotorArm\R2\pac_official\source`  
WSL 路径：`/root/r2/pac`（指向同一目录的 ASCII 软链接）

## 1. 版本固定

| 项目 | 值 |
|---|---|
| 仓库 | `https://github.com/SaxionMechatronics/predictive-admittance-control-standalone` |
| HEAD commit | `0794c77f0799fb21c70391e8d89a868598b4495b` |
| commit 时间 | `2026-01-04T13:08:52+01:00` |
| commit 信息 | `update readme` |
| 主入口 | `pac_standalone.py` |
| 主入口 blob SHA-1 | `5eb66e9f0eb9d1b74d66fc747c3f2b9ad08aa519` |
| 主入口 SHA-256 | `d2becf4cbc8ced7913b89fc4d65fdd6cbf3e83c4e051e71dffed1ee7b0e4faa3` |
| 工作树状态 | 干净；`git diff --quiet` 返回 0；所有子模块干净 |
| 许可证 | **仓库内没有 LICENSE / COPYING / NOTICE 文件** |

主仓库通过 `gh-proxy.com` 镜像取得，`origin` 被写为该镜像 URL；远端内容与 GitHub 仓库对应提交一致，但这本身不是独立的上游签名验证。

## 2. 子模块

| 子模块 | commit | 许可证 / 状态 |
|---|---|---|
| `3rd_party/acados` | `0aff8c2dc26f00136e006408a30b224fb53a0617` | 2-Clause BSD |
| `3rd_party/acados/external/blasfeo` | `75078e2b6153d1c8bc5329e83a82d4d4d3eefd76` | 子模块自带许可证；本次未逐条复核 |
| `3rd_party/acados/external/hpipm` | `57c5dba41909787ea5460aebf7fa03f384f871be` | 子模块自带许可证；本次未逐条复核 |

`acados` 以 `ACADOS_WITH_QPOASES=OFF`、`ACADOS_WITH_OSQP=OFF` 构建；`libacados.so`、`libblasfeo.so`、`libhpipm.so` 均已生成。`t_renderer` 使用 v0.0.34 预编译二进制，模板渲染与代码生成均成功；其 `--version` 参数会 panic，不影响实际生成路径。

## 3. 代码—论文关系

仓库 README 自述为 “A standalone implementation ... simple educational implementation of the method proposed in [1]”。因此它的身份是：

- **作者参与维护的独立开源实现**；
- **不是**论文投稿时使用的 MATLAB-Simulink / MATMPC / qpOASES 原始实验代码；
- 代码在 2026-01 更新，晚于 2025 论文，参数与论文 Table I/II 存在系统性差异。

因此本次允许声明 `OFFICIAL_AUTHOR_REPO_CODE_RUN`，不允许声明 `PAPER_EXPERIMENT_REPRODUCED`。

## 4. 运行包装的改动边界

两次运行都没有修改仓库内任何方法文件。两个包装脚本位于运行目录：

| 文件 | 改动 | 是否影响方法 |
|---|---|---|
| `run_01_example4/pac_example4_headless.py` | 仅把 `mujoco.viewer.launch_passive` 替换为 no-op viewer；`sync`/`close`/`is_running` 无操作 | 否 |
| `run_02_example4_status/pac_example4_status.py` | 在同一 no-op viewer 基础上，在原始 `compute_control` 返回后只读调用 `self.solver.get_status()` 并保存 | 否；两次轨迹逐位相同，见 `common_evaluation/pac_run_comparison.json` |

wrapper 没有改控制器参数、模型、任务、参考、接触参数或控制循环。`pac_standalone.py` 的 blob 与 HEAD 完全一致。

## 5. 许可证风险

**未解决。** 仓库没有许可证文件。按默认版权规则，公开可读不等于允许复制、修改、再分发或用于可发表成果。Stage 1 的内部复现可以继续，但在论文、开源发布或对外分发之前必须取得作者书面许可，或改用有明确许可证的实现。该风险已记入 `R2_FAILURE_LEDGER.md`（FL-07）。

## 6. 证据文件

- `source_audit/sha256_manifest.csv`：40 个源码、脚本、日志、指标与图像文件的 SHA-256。
- `source_audit/submodule_clone.log`、`acados_submodules.log`：子模块获取与失败记录。
- `environment/PACKAGE_VERSIONS.json`：环境与依赖版本。
