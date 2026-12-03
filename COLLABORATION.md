# 协作与复现

## 工作方式

- 默认从 `main` 建功能分支，建议 `codex/<task>` 或 `<name>/<task>`；通过 Pull Request 合并。
- 不改已验收实验的 `source/`、`result.json`、预注册和 hash。新实验新目录，失败照记；不要覆盖已有结果。
- 提交中说明：改了什么、为什么、运行命令、原始数字、未达标项。不能只用截图或“看起来正常”作为通过依据。
- 英文仿真面板；实体方向键平移、Ctrl+↑/↓ 升降、F8 接管、Enter 恢复。实体输入必须留证，不拿脚本模拟冒充。
- 不提交 API key、GitHub token、`.env`、缓存、显存转储、模型权重、大体积渲染或完整实验目录。此仓库用选择清单建立首次提交。

## 已使用环境

- Windows，Python **3.12.16**；本机解释器原路径为 `D:\Software\Miniconda3\envs\vla\python.exe`。
- Isaac Sim 6.2 / Isaac Lab 3.0 的本项目安装；应核对具体发行构建，不假设其他版本完全兼容。
- 已安装包：NumPy 2.3.1、SciPy 1.17.0、PyTorch 2.11.0+cu128、Matplotlib 3.10.8、Pillow 12.3.0。以上是环境记录，不是经验证的通用 pip 安装配方。
- WSL Ubuntu 20.04 / ROS Noetic；EGO 工作区 `/root/ego_pipeline_20261203`。没有启动 ROS2 或 Isaac 自带理想无人机跟随器。

## 外部依赖与资产

1. EGO-Swarm：`https://github.com/ZJU-FAST-Lab/ego-planner-swarm`，基点提交 `92fe9f7227b2da819133eb8e0e8c7fc000f6ae20`。克隆到 `external/ego_planner_swarm_20261203`，再应用 `research/EGO_ISAAC_ADAPTER_20261203.patch`。上游 GPL 许可需保留；本仓库不把其整库复制上传。
2. 将源码放入 ROS catkin 工作区。安装构建依赖（本机曾补装 `ros-noetic-roslint`），先生成 `multi_map_server_generate_messages`，再 `catkin_make -DCMAKE_BUILD_TYPE=Release -j2`。参考 `r3_collision_inject_20261115/build_ego_baseline.sh`，按本机路径调整。
3. 机器人基模型、SO101 主臂、手柄 STL、校园 USD 不包含在普通 Git 提交中。按 [assets/README_COLLAB.md](assets/README_COLLAB.md) 从项目负责人处取得同版本文件，并核对路径和 hash。
4. 冻结 teleop 的 `BASE` 仍指向原研究机的聊天目录；90° 候选 USD 也有原机绝对 reference。**不得直接改已验收源码/资产再声称是原验收复现**。新机器请建立独立配置或迁移副本，记录路径映射并核对 USD 合成结果、质量、关节、挂载方向，然后另做物理验收。

## 启动顺序（原环境模板）

1. 运行 `make_ego_isaac_launch.py` 生成 launch；使用全新结果目录名。
2. WSL 执行 `run_ego_isaac_ros.sh <结果目录名>`，独立 master 11540、UDP 11541。只清理自己启动的 PID，不全局 pkill。
3. 用 `wsl hostname -I` 确认 WSL IP。Windows 中运行：

```powershell
& '<isaac-python>' -u -X utf8 r3_collision_inject_20261115/run_ego_isaac.py `
  --out '<新结果目录名>' --host '<WSL-IP>' --mission roundtrip --hold 900
```

4. 先通过无障碍往返，再运行受控 `inspection`。校园模式先运行 `prepare_ego_campus_site.py`，核准 `selected_site.json` 后用 `--mission campus`；脚本中的原机路径需用独立迁移配置替换。
5. `--scripted-handoff` 是自动 smoke test，不能计作实体键盘验收；`--keyboard-checkpoint` 才会等待人工操作。

## 数据与可复核性

选定原始证据在 `artifacts/` 中以 gzip 存储，见 `artifacts/manifest.json`。SHA256 对应解压后的原始文件字节；压缩副本不改变原文件。完整历史语料、模型权重与渲染未上传；若报告引用的旧文件不在仓库，请向负责人取得，不能假设该文件为空或实验通过。

成功证据同时看 `result.json`、`contact_probe.json`、原生接触报告、`trace.jsonl`、`events.json` 和源码 provenance。净力传感器与原生接触报告有不同语义，零接触不等于连续扫掠安全认证。

工作树最近新增了命令断流锁存保持的逻辑测试；完整 PhysX 网络断流验收仍未完成。复现已通过的校园 b 轮请使用其归档源码，而非未经区分地使用最新工作树。
