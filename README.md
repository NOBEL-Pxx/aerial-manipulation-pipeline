# Aerial Manipulation Pipeline / 青苗计划

机载 SO-ARM101 + 四旋翼的物理仿真、遥操作与视觉巡检协作仓库。

**当前优先级是跑通成熟规划器与实际物理执行的端到端 pipeline。研究结果有适用范围；不能把历史交接中的设想或局部通过当作整机验收。**

## 当前已验证（2026-12-03）

| 流程 | 实测结果 | 证据 |
|---|---|---|
| EGO-Swarm 官方单机 demo | 规划、指令、理想运动反馈链连通；不是 PhysX 验收 | `results/ego_swarm_smoke_20261203/` |
| EGO → 冻结飞控 → Isaac 无障碍往返 | 约 16 m；跟踪 RMS 24.6 mm；监测接触为 0 | `results/ego_isaac_roundtrip_20261203_c/` |
| 校园 v3 真实立面附近短程巡检 | RGB-D 发现新增障碍、绕行、拍摄、脚本接管恢复、返航；路径 20.20 m；自动跟踪 RMS 14.11 mm；返回悬停误差 29.78 mm；净力和原生冲量接触帧均为 0 | `results/ego_isaac_campus_20261203_b/` |
| 含碰撞正样本的冻结包络挑战集 | 4 个碰撞正样本全部判危险；4 个安全样本中保守拒绝从 4 降到 2；影子预测未实际拦截 | `results/pose_collision_challenge_20261203/` |

**未核准/限制**：实体 Ctrl+↑/↓ 与 Enter 的按键证据仍未核准；脚本与 GUI 恢复不能替代实体验收。接管期间存在短时推力分配缩放。校园任务是局部立面附近起飞区的短程任务，未覆盖全校长航段、移动障碍或连续扫掠安全证明。校园视觉与碰撞 proxy 有偏移。CausalPhi 未接管低层控制。

## 合作者先读

1. [最新工程说明](research/EGO_ISAAC_PIPELINE_20261203.md)：接口、运行结果、失败记录、适用边界。
2. [技术调研与路线](research/PIPELINE_REBASE_20261203.md)：EGO、AM-Planner、SUPER 等的分工与成熟基线。
3. [协作与复现](COLLABORATION.md)：环境、资产准备、原始数据、分支规则。
4. [外部协作历史索引](INDEX_外部协作.md)：历史材料入口；其中状态和默认参数已过时，以对应冻结证据及最新说明为准。

## 代码地图

- `ego_isaac_pipeline.py`：独立任务层与参考仲裁；不改冻结 FlightController。
- `r3_collision_inject_20261115/run_ego_isaac.py`：冻结入口装载、AST 核对、源码归档。
- `r3_collision_inject_20261115/ego_ros_udp_bridge.py`：ROS1/UDP 实测里程计与轨迹参考接口。
- `r3_collision_inject_20261115/make_ego_isaac_launch.py`：生成不含理想跟随器的 ROS launch。
- `results/braking_boundary_20261120/source/`：本轮使用的冻结飞控与依赖。
- `results/ego_isaac_campus_20261203_b/source/`：该次成功验收实际执行的任务源码。**工作树后续修改不等于该次实际执行版本。**
- `FixedRotorArm/`、根目录其余脚本：先前整机规划、控制、接触及辨识支线。部分仍为探索代码，不能当成已通过的功能。
- `research/`：研究与实验说明；`artifacts/`：选定原始证据的压缩副本及 SHA256。

## 快速开始

本项目来自 Windows + WSL 的研究工作区，**不是 clone 后即可运行的跨平台发行版**。Isaac Sim/Isaac Lab、原始机器人与校园资产、ROS 工作区需要另行准备；部分历史代码仍有绝对路径。先按 [COLLABORATION.md](COLLABORATION.md) 核对环境与路径，再运行。

冻结控制周期 `dt=1/60`；当前认可的机械臂安装是显式指定的 90° 资产。不得依赖 `teleop_m1.py` 的历史默认资产来推断安装方向。
