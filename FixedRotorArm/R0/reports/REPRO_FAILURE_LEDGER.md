# REPRO_FAILURE_LEDGER — R0 复现失败与未闭合问题台账

- 最后更新：2026-11-27（UTC+8）
- 规则：任何“未完成 / 有缺陷 / 不可复现”的事项必须先进入本台账，再在对应报告里引用台账 ID；不得在总结里静默跳过。

| ID | 阶段 | 事项 | 证据 | 影响 | 当前状态 | 下一步 |
|---|---|---|---|---|---|---|
| R0-F01 | R0.1 | README 声称 MIT，但仓库根目录及全树无本项目 `LICENSE`；`package.xml` 写 `<license>TODO</license>` | `git ls-files` 无根 `LICENSE`；仅第三方 `DecompROS/LICENSE` | 无法确认再分发/修改后发布的授权 | OPEN | 向作者确认许可证；在此之前只做本地复现，不复制代码对外发布 |
| R0-F02 | R0.1 | 仓库无 tag/release，论文未给 commit SHA；代码与 IEEE 正式版无作者显式版本绑定 | `git tag` 为空；9 个提交，HEAD 为 2025-12-12 README 更新 | 只能声明“同一团队配套代码”，不能声明逐条对应 | OPEN | 固定 `7ea9a0a4c5a338efee1bf97c7f7e3e638e7d0d5d`，报告中始终写该 SHA |
| R0-F03 | R0.1 | 论文代码链接为 `SYSUHILAB/am-planner`，无连字符地址不可克隆 | `git ls-remote https://github.com/SYSUHILAB/am-planner.git` 失败；实际 `SYSU-HILAB` 成功 | 按论文链接复现会直接失败 | RESOLVED_BY_ACTUAL_URL | 所有命令使用 `https://github.com/SYSU-HILAB/am-planner.git` |
| R0-F04 | R0.1 | `conda env create -n am python==3.8` 不是可靠的环境创建命令 | README 原文；`env create` 通常读 `environment.yml` | 照抄可能失败或创建错误环境 | RESOLVED_BY_ENV_STRATEGY | R0.2 不使用 conda，改用系统 Python 3.8.10；版本与路径已记录 |
| R0-F05 | R0.1 | IL 运行路径不一致：`il.sh` 在仓库根目录运行，但脚本读 `checkpoints/Polynomial-DiT-local/...` 与 `datasets/...` | `shfiles/il_guided.py` 第 39–44 行；`il.sh` 只做 `python3 -m shfiles.il_guided` | IL 复现可能找不到 checkpoint/data | OPEN | R0.4 前先确认作者期望 cwd，或建立显式软链接并记录 |
| R0-F06 | R0.1 | 主仓库无 IL DiT checkpoint；需外部 `Polynomial_DiT` + HuggingFace 下载 | 主仓库只有 workspace/forward `.pth`；HF `dwl1437/Polynomial-DiT` 有 3 个 checkpoint | 只克隆主仓库无法跑 IL | OPEN | R0.4 前下载并校验 HF 文件哈希 |
| R0-F07 | R0.1 | `wind`、`cross` 无公开仿真配置 | 仓库无 `wind.yaml`/`cross.yaml` 或对应 launch；仅论文描述 | 不能声称复现 9 个技能中的这两个 | OPEN | 在 R0.3 报告中标 `NOT_AVAILABLE`，不寻找替代任务冒充 |
| R0-F08 | R0.1 | `lift`/`write`/`pull` 无逐项论文数值表 | 论文只有定性描述与写字误差中位数；无逐任务规划时间/末端误差表 | 无法给出“论文目标值”做逐项偏差 | OPEN | 标 `NOT_REPORTED`；只报告仓库默认配置实测值 |
| R0-F09 | R0.1 | `pull.num_points=4` 与 5 个 `inter_points` 不一致 | `tasks.yaml` pull 段；`plan_manage.cpp::otherModeInit()` 不读 `num_points`，遍历数组 | 文档/配置噪声；实际加载 5 点 | RESOLVED_BY_CODE_READ | 报告中写“实际使用 5 个点”，不改作者配置 |
| R0-F10 | R0.1 | `forward_weight.pth` 存在，但未找到 `PyTorchForwardModel` 调用点 | 全树 `.h/.cc/.cpp` 搜索只找到类定义/权重路径，无实例化调用 | 该权重可能是死资产；不能据此声称“前向模型已复现” | OPEN | 运行期用 `strace`/日志确认是否加载；报告标 `UNUSED_OR_INDIRECT` |
| R0-F11 | R0.1 | 论文写 C++11，CMake 强制 C++14 | `CMakeLists.txt` 两处 `-std=c++14` | 按论文标准可能编译失败；按代码标准才可行 | RESOLVED_BY_CODE | 使用 C++14，并在环境报告中记录偏差 |
| R0-F12 | R0.1 | URDF 只是显示模型：`body` 无惯性、主动关节 `effort=0/velocity=0` | `arm.xacro` 全文；10 joint / 9 revolute / 3 active | 不能把 URDF 当动力学真值 | OPEN | 动力学检查必须基于规划器 C++ 模型或另建 MuJoCo 模型 |
| R0-F13 | R0.1 | 默认运行不含闭环动力学：`simulator.xml` 的 simulator、SO3 控制、点云节点全部被注释 | `simulator.xml` 全文；`run_in_sim_*.launch` 只含 `se3_node` 与 `jps3d` | 只能复现“规划轨迹”；不能声称复现机体跟踪、接触力或闭环误差 | OPEN | R0.3 明确标注 `PLANNER_ONLY`；闭环另立 R0.5/R0.6 |
| R0-F14 | R0.2 | CPU-only 首次加载 workspace 权重时 `se3_node` abort（exit code -6） | `Attempting to deserialize object on a CUDA device but torch.cuda.is_available() is False`；`workspace_model.h` 把 `map_location` 以 dict 位置参数传入 | 不修则任何 CPU 运行都无法开始 | RESOLVED_BY_R0_COMPAT_01 | 最小补丁把 `device` 作为 `torch.load` 第二位置参数；只改加载兼容，不改模型/任务/约束 |
| R0-F15 | R0.3 | `write` 在 180 s 预算内无轨迹；另一次 500 s 实际超过 1 h 仍无轨迹 | `write/launch.log` 76,566 bytes，3,589 条 cost；首 `6.20901e17`，末 `1.53643e7`；`/trajectory` 0 bytes；诊断见 `REPRO_WRITE_PULL_ATTRIBUTION.md` | `write` 不能算原始任务通过；无法给规划时间/误差 | OPEN（NON_RETURN_DIAGNOSED） | 原始默认配置仍未通过；不得改作者参数制造成功 |
| R0-F16 | R0.3 | `pull` 240 s 无轨迹；更早 120 s 也无轨迹 | `pull/launch.log` 103,475 bytes，6,296 条 cost；`1.83542e11` → `7130.85`；`/trajectory` 0 bytes；`LAUNCH_RC=124`；诊断见 `REPRO_WRITE_PULL_ATTRIBUTION.md` | `pull` 不能算原始任务通过 | OPEN（NON_RETURN_DIAGNOSED） | 原始默认配置仍未通过；不把长预算失败直接归因于算法 |
| R0-F26 | R0.3 | `write`/`pull` 默认非返回机制：`OptRelTol1=1e-8` + LBFGS `max_iterations=0` + `g_epsilon=1e-32`，且 `optimize()` 不检查返回码；`write` 另有 `-1004` 线搜索耗尽 | `REPRO_WRITE_PULL_ATTRIBUTION.md` 第 2–5 节；`R0/results/diag/diag_iter10000/write`、`diag_iter3000/pull` | 可解释“长时间/永不返回”，但不能归因于单一 CPU 预算 | RESOLVED_BY_R0_DIAG_02 | 报告中把“默认无返回”和“限迭代/放宽容差后的返回”分开写 |
| R0-F27 | R0.3 | 限迭代或放宽容差后得到的 `write`/`pull` 轨迹仍违反速度/角速率/臂速上限 | `write` +7.141%/+3.785%/+0.828%；`pull` +1.105%/+0.486%/+0.442%（`diag_iter10000/write`、`diag_iter3000/pull`） | 不能把有限迭代轨迹当作约束满足的原始运行；Level 1 仍不成立 | OPEN | 不下“任务不可行”结论；若要做修复分支，必须单独标注为非原始配置 |
| R0-F28 | R0.4 | Table I 精确场景未公开：倾斜角、初始位置、目标坐标、SFC 参数均未在论文/仓库给出 | 论文正文；`se3_planner.cc::SfcGenerate` 只有 active 分支 | 只能做独立重建，不能标 `PAPER_RESULT_REPRODUCED` | OPEN | 向作者索取 Table I 场景；否则保留 20/30/40° 三档全部结果 |
| R0-F29 | R0.4 | 仓库无 ablated SFC 开关，作者 (b) 的手工约束实现不可见 | 全仓库 `ablat`/`ablation` 检索为空；仅一个 release commit | 消融结果只能是独立重建 | OPEN | 在报告中始终标 `INDEPENDENT_EXPERIMENT_RECONSTRUCTION`；不得冒充作者实现 |
| R0-F30 | R0.4 | Table I proposed 20° 两阶段 LBFGS 均 `ret=-1004`，且 body rate/arm 超限 | `R0/results/table1/tilt20/launch.log`；`REPRO_CONTINUOUS_TIME.md` | cost 接近论文但非收敛、非可行；不能称 `PAPER_RESULT_REPRODUCED` | OPEN | 先闭合求解器返回与约束；或只把它作为“独立重建的数值近似” |
| R0-F31 | R0.4 | Table I ablated 0.30 的全 SFC 覆盖率仍约 98.7%，标准长条多面体重新覆盖目标 | `R0/results/table1_hollow030/tilt20_hollow030/launch.log`；`polyhedra.json`；`REPRO_TABLE_I.md` 2.5 节 | 旧分支 active-pair 28.778% 不能等同于论文全 SFC 27.1% | RESOLVED_BY_TRUE_HOLLOW_030 | true hollow 后 `remaining_target_cover=0`，4 个多面体目标余量全 `>0`，全 SFC 28.778%（论文 27.1%，+1.678 pp）；cost/距离差异另记 Table I 状态 |
| R0-F32 | R0.4 | 原始 `grasp/lift` 发布轨迹分别违反 body rate / body speed；原始日志无 `[DIAG] ret` | `R0/reports/continuous_time_audit/continuous_time_audit.json` | 不能称 `TRAJECTORY_FEASIBLE`；`OPTIMIZER_RETURN_OK=NOT_REPORTED` | OPEN | 在正式报告中保持三态分离；不把“有轨迹”写成“任务可行” |
| R0-F33 | R0.4 | Table III 未执行；仓库 `map/narrow.py` 与论文 Narrow Gate/Tilted Hole/Random Cubes 均不匹配 | `narrow.py` 硬编码 gap `0.30`、wall `2.0×0.5`；全仓库无 Table III 生成器/launch 引用；无随机种子/碰撞检测代码 | 不能直接运行作者 Table III | OPEN | 独立重建三种场景与碰撞检测后再做 27 trials；不得把 `narrow.py` 当 Table III 实现 |
| R0-F34 | R0.4 | Table II/IL 未执行：无 checkpoint、数据、作者 `strike` 配置 | `REPRO_ABLATION.md` 第 4 节；`R0-F05/F06` | 不能给出 IL 消融成功率/cost/时间 | OPEN | 获取并校验 checkpoint/data 后再跑；不得用 `MultiLayerOpt=False` 冒充 IL 关闭 |
| R0-F17 | R0.3 | `timeout` 只杀 `roslaunch` 父进程，`se3_node` 子进程残留并继续占 CPU | 500 s 运行中 `se3_node` 约 99% CPU；手动 `pkill` 后 `ps` 确认无残留 | 会污染后续运行/计时 | RESOLVED_BY_MANUAL_CLEANUP | 每次运行后检查 `pgrep -af se3_node`；脚本被工具超时杀掉时手动清理 |
| R0-F18 | R0.3 | `rostopic echo -n 1` 收到消息后不一定立即退出，`trajectory_arrival_epoch` 被拖到 timeout | `lift` 记录 47.58 s，而 header stamp 计算为 10.56 s | 规划耗时不可信 | RESOLVED_BY_METHOD_CHANGE | 统一用 `/trajectory` header stamp 减 `start_epoch.txt`，并注明不是论文定义 |
| R0-F19 | R0.3 | 没有闭环控制器/被控对象，无法测末端位姿跟踪误差 | 默认 launch 无 `so3_control`/`quadrotor_simulator_so3` | 不能把规划端点残差叫跟踪误差 | OPEN | 标 `NOT_MEASURED`；R0.5 另建闭环适配层后再谈跟踪 |
| R0-F20 | R0.3 | `trajectory_arm` 只有 delta 末端 3 平移，不是主动关节角；URDF 主动关节 `effort=0/velocity=0`、无惯性 | `arm.xacro`；`TrajToMsg` 只发 arm position | 不能声称关节运动/力矩复现 | OPEN | 需要 delta 逆解 + 关节限幅检查；或明确标 `NOT_EVALUATED` |
| R0-F21 | R0.3 | 未做轨迹与地图的最小间隙/占用检查 | 未保存 `/random_complex/global_map`；JPS 路径≠连续轨迹无碰撞 | 不能声称碰撞安全 | OPEN | 采图后做离散轨迹 clearance；在此之前标 `NOT_EVALUATED` |
| R0-F22 | R0.6 | 论文 2 未发现官方代码/项目页/补充代码链接 | arXiv、作者页、TU Delft Repository、GitHub 检索均无 | 任何实现只能是独立实现 | OPEN | 所有产物标 `INDEPENDENT_PAPER_REIMPLEMENTATION`，不得标 `OFFICIAL_CODE_REPRODUCED` |
| R0-F23 | R0.1 | 论文 1 Table II 的 HTML 表头残缺，列定义需回 PDF 核对 | arXiv HTML 表格单元格错位/缺表头 | 直接引用列名可能错 | OPEN | R0.4 前用 PDF 表格逐列核对；未核对前不写列名结论 |
| R0-F24 | R0.7 | Level 0 未认证：无根 LICENSE、无 tag/论文未给 commit、IL 外部仓库未端到端验证 | `REPRO_SOURCE_AUDIT.md` 第 10 节 | 不能宣称 `SOURCE_VERIFIED` | OPEN | 向作者确认许可证；固定 SHA；完成 IL 路径验证后再评 |
| R0-F25 | R0.5/R0.6 | MuJoCo 三关节迁移、论文 2 单关节模型/控制器均未开始 | `REPRO_TRANSFER_REPORT.md` 仅为状态报告，无实测内容 | 不能宣称 Level 3/4 | OPEN | 先完成 R0.4/R0.5 的独立适配层；本阶段只交状态报告，不交虚假迁移结果 |


## 已尝试但未完成的环境动作

| 时间 | 动作 | 结果 | 日志/证据 |
|---|---|---|---|
| 2026-11-27 | 在现有 WSL `Ubuntu 22.04` 上直接安装 ROS/依赖 | **未执行、不采用**；按 R0.2 要求保护现有环境 | `wsl -l -v` 显示 Ubuntu 22.04 单独存在；未改动 |
| 2026-11-27 | 导入隔离发行版 `am-repro-2004` | 成功；Ubuntu 20.04.5 base，root，WSL2 | `wsl -l -v`；`/etc/os-release` |
| 2026-11-27 | 安装基础构建依赖 | 成功 | `R0/logs/r02_apt_base.log`，`EXIT=True` |
| 2026-11-27 | 安装 ROS Noetic | 成功；key 过期/下载重置后改用 keyserver 公钥 | `R0/logs/r02_ros_noetic.log`，`EXIT=True` |
| 2026-11-27 | 编译安装 autodiff | 成功；commit `b0a4fe...`，`/usr/local` | `R0/logs/r02_autodiff.log`，`EXIT=True` |
| 2026-11-27 | 安装 pip 依赖 | 成功；`torch 2.4.1+cpu`、`numpy 1.24.4` | `R0/logs/r02_pip.log` |
| 2026-11-27 | `catkin build plan_manage` 第一次 | 失败：`decomp_ros_utils` 找不到 `rvizConfig.cmake` | 构建日志；安装 `ros-noetic-rviz` 后重建 |
| 2026-11-27 | `catkin build plan_manage` 第二次 | 成功：9 包全过，2 包 warning，`CATKIN_BUILD_EXIT=0` | `R0/logs/r02_catkin_build.log` |
| 2026-11-27 | `lift` 第一次运行 | 失败：CPU-only 权重反序列化 abort（exit code -6） | `R0-F14`；`R0-COMPAT-01` 修复后成功 |
| 2026-11-27 | `grasp` 运行 | 成功发布 4 段轨迹 | `R0/results/original/grasp` |
| 2026-11-27 | `write` 运行 | 未完成：180 s 无轨迹；500 s 运行超过 1 h，手动终止 | `R0/results/original/write/launch.log`；`R0-F15` |
| 2026-11-27 | `pull` 运行 | 未完成：240 s 无轨迹，`LAUNCH_RC=124` | `R0/results/original/pull/launch.log`；`R0-F16` |
| 2026-11-27 | `pull` 120 s 运行 | 未完成：无轨迹，末 cost 约 `7346.65` | 早期日志；不覆盖 240 s 结果 |
| 2026-11-27 | `R0-DIAG-02` 诊断补丁构建 | 成功：`AM_MAX_ITER` 可选上限 + `[DIAG]` 打印；9 包通过 | `R0/env/patches/r0_diag_02_max_iter_diag.patch`；WSL `/root/r0_diag_build.log` |
| 2026-11-27 | `write` 限 10000 次诊断 | 返回：`ret=-1004`，7881 iter，594.736 s，有轨迹但约束越界 | `R0/results/diag/diag_iter10000/write` |
| 2026-11-27 | `pull` 限 3000 次诊断 | 返回：`ret=-1003`，3000 iter，366.646 s，有轨迹但约束越界 | `R0/results/diag/diag_iter3000/pull` |
| 2026-11-27 | `write`/`pull` 仅放宽 `OptRelTol1` 至 `1e-4` 的诊断 | 均返回：`write ret=1/700 iter`、`pull ret=1/546 iter`；轨迹仍约束越界；配置已恢复 | `R0/results/diag/diag_tol1e-4/{write,pull}`；`R0-F26/F27` |
| 2026-11-27 | `write`/`pull` 清理 | 成功：`pkill` 后 `ps` 无残留 | `pgrep -af se3_node` 空 |

## 台账统计

- OPEN：25
- RESOLVED_BY_*：9
- 其中阻塞 Level 0：`R0-F01`、`R0-F02`、`R0-F05`、`R0-F06`、`R0-F24`
- 其中阻塞 Level 1：`R0-F15`、`R0-F16`、`R0-F27`
- 其中阻塞 Level 2：`R0-F19`、`R0-F20`、`R0-F21`、`R0-F28`、`R0-F29`、`R0-F30`、`R0-F32`、`R0-F33`、`R0-F34`
- 其中阻塞 Level 3/4：`R0-F25`、`R0-F22`

