# REPRO_SOURCE_AUDIT — R0.1 主复现对象源码与论文对应审计

- 审计时间：2026-11-27（UTC+8）
- 审计范围：仅限论文、官方仓库、依赖清单、模型/权重/任务配置的**来源与完整性**；不包含任何性能结论。
- 本轮结论：**SOURCE_AVAILABLE，LEVEL_0 暂不认证**。论文和仓库已定位并完整克隆，但许可证文件缺失、无 release/tag、论文与代码的版本对应不是作者显式声明，且依赖尚未在隔离环境完成安装验证。上述任一未闭合前，不写 `SOURCE_VERIFIED`。

---

## 1. 论文正式信息

| 项目 | 记录 |
|---|---|
| 标题 | Whole-Body Integrated Motion Planning for Aerial Manipulators |
| 作者 | Weiliang Deng, Hongming Chen, Biyu Ye, Haoran Chen, Ziliang Li, Ximin Lyu |
| 期刊 | IEEE Transactions on Robotics |
| 卷/页 | Vol. 41, pp. 6661–6679 |
| DOI | 10.1109/TRO.2025.3626619 |
| IEEE 在线日期 | 2025-10-28 |
| 审稿时间线（arXiv v2 首页） | 2025-01-15 投稿；2025-06-28 修回；2025-09-26 接收 |
| arXiv | `arXiv:2501.06493`；v1 2025-01-11；v2 2025-09-29 |
| 论文声明的代码地址 | `https://github.com/SYSUHILAB/am-planner`（无连字符，当前离线不可用） |
| 实际可用仓库 | `https://github.com/SYSU-HILAB/am-planner`（有连字符） |

来源：IEEE Xplore 文献页/作者页、ORCID 记录、arXiv HTML v2。

**对应关系判断**：论文 v2 与 IEEE 正式版在摘要、贡献点和实验描述上一致；代码仓库 README 明确引用该 T-RO 论文与 DOI。仓库无 release/tag，论文也未给出 commit SHA，因此**只能确认“同一作者团队的论文配套代码”，不能确认“某 commit 与 IEEE 正式版逐条对应”**。

---

## 2. 仓库来源与完整性

| 项目 | 记录 |
|---|---|
| 实际克隆地址 | `https://github.com/SYSU-HILAB/am-planner.git` |
| 默认分支 | `main` |
| HEAD commit | `7ea9a0a4c5a338efee1bf97c7f7e3e638e7d0d5d` |
| HEAD 提交时间/标题 | 2025-12-12 17:32:40 +0800 / `update readme` |
| 根 tree | `4d142fe7d965f25256585a3292018fe792b9d1b5` |
| 提交总数 | 9 |
| 标签/Release | 无 tag；无 GitHub Release |
| 子模块 / Git LFS | 无 `.gitmodules`；`git submodule status` 为空；`git lfs ls-files` 为空 |
| 工作区状态 | `git status --short` 为空（干净） |
| 对象完整性 | `git fsck --full` 无报错 |
| 文件数 / 总字节 | 643 个文件 / 76,074,196 bytes（工作区，不含 `.git`） |
| 本地归档 | `R0/upstream/am-planner-7ea9a0a.zip` |
| 归档 SHA-256 | `D3FFB8E5B1C760FBF931F093E07E22B088CA8E9CC3F1B5373B6693CE3BF731DA` |

关键提交链：

```text
2e7e721 2025-09-30 init commit
0287112 2025-09-30 update link
2268b32 2025-09-30 update link
40193e6 2025-12-06 release the code
1bfdcec 2025-12-06 update readme
ca13a4f 2025-12-06 update link
fe665b1 2025-12-06 update readme
ad134ec 2025-12-06 update readme
7ea9a0a 2025-12-12 update readme
```

**完整性结论**：源码树完整，无缺失子模块、无 LFS 指针；但仓库只有 `main` 单一分支、无版本标签。复现必须固定上述 commit，不能把 `main` 后续变化当作同一版本。

关键文件 SHA-256（用于后续比对，避免代码被静默改动）：

| 文件 | SHA-256 |
|---|---|
| `README.md` | `F3B3CE2AB2F3D99982BA7A852A2BDA2B56F3A0B6489FDC4E4ED57D6DD0549A4A` |
| `requirements.txt` | `88C3528DA48A6EB960B8D1C8C0B567BB46ED57163622EC2F24BC83A4F6778126` |
| `src/plan/plan_manage/launch/tasks.yaml` | `0DB984AEF080D7C4CA5E320755594E249AFC4F7121ED04AC416E4E0CC92EC2D7` |
| `src/plan/traj_opt/weights/forward_weight.pth` | `4A66DDBE8195222A8F7FCFFA451CA54A87F1649C7A46071782BD17B4E5D6090B` |
| `src/plan/traj_opt/weights/workspace_probability_weight.pth` | `506F59645E3E076C3910774054D0538A7664362E39CECB9B06E2D5E01AECCA49` |
| `src/uam_sim/delta-display/delta_display/urdf/arm.xacro` | `8489DA676645EDEBDE53E0AC352A48BC1A3096F5EE41BB86122AFDACA5CA6DB1` |

---

## 3. 许可证与复用边界

- README 第 7 节声称：`This project is licensed under the MIT License - see the LICENSE file for details.`
- 仓库根目录及全树**没有 `LICENSE` 文件**。唯一名为 `LICENSE` 的文件属于第三方 `src/plan/uitls/sfc/DecompROS/LICENSE`，不是本项目许可证。
- 多个 `package.xml` 使用 `<license>TODO</license>`。
- 结论：**MIT 声明未以许可证文本落地，当前不能把该仓库当作已明确 MIT 授权的代码使用**。这不是性能问题，但会阻断“复制/修改后对外发布”的合规前提。
- R0 处理：只做本地复现与内部基线；任何再分发、修改后开源、论文代码附录，都必须先向作者确认许可证，或只引用公开仓库链接，不复制其代码。

---

## 4. README 声明与仓库/论文的差异

| 项目 | README/论文声明 | 仓库实际 | 审计判断 |
|---|---|---|---|
| 依赖环境 | ROS Noetic、Python 3.8、CUDA 11.8（推荐） | 代码用 pybind11 嵌入 Python；`workspace_model.h` 显式 `cuda.is_available() ? "cuda" : "cpu"` | CUDA **不是硬要求**；CPU 路径存在。必须实测 CPU 能否完成全部默认任务 |
| 论文实现环境 | Ubuntu 20.04 + ROS Noetic + C++11 | CMake 强制 `-std=c++14` | 论文与代码的 C++ 标准不一致；按代码要求用 C++14 |
| 代码地址 | 论文写 `SYSUHILAB`（无连字符） | 实际仓库 `SYSU-HILAB`；无连字符地址不可克隆 | 论文链接存在拼写/迁移问题；以有连字符地址为准 |
| 许可证 | MIT | 无 `LICENSE` | 未闭合，见第 3 节 |
| IL 模型 | 外部 `Polynomial_DiT`，`checkpoints/download.py` | 主仓库含两个 `.pth`，但那是 workspace/forward 网络，不是 DiT | 主仓库权重不能替代 IL checkpoint；IL 需额外下载 |
| 任务配置 | 论文展示 9 个技能 | 仓库只有 7 个任务 YAML：grasp、strike、lift、press、write、push、pull；无 wind、cross | wind/cross 无公开仿真配置，不能声称可复现这两个技能 |
| 默认示例 | `run.sh` 注释列出 grasp/strike/other | `run.sh` 默认启用 **grasp**；`run_in_sim_other.launch` 默认 `task=write` | “默认示例”需明确选哪一个，不能笼统称为“基础全身规划” |
| `tasks.yaml` | README 说可用任务包括 lift、write、pull | `tasks.yaml` 只有 push、pull、lift、press、write；grasp/strike 用独立 launch | 任务入口分散，必须按 launch 分别复现 |
| Python 环境创建 | `conda env create -n am python==3.8` | 该命令不是 `conda create` 的标准写法，且 `env create` 通常读取 `environment.yml` | 安装命令需改写并记录；不能照抄后宣称成功 |
| IL 运行路径 | `./shfiles/il.sh` 直接运行 | `shfiles/il_guided.py` 从当前工作目录读 `checkpoints/Polynomial-DiT-local/...` 和 `datasets/strike_processed.txt`，同时 `import dit.Polynomial_DiT...` | 仓库根目录直接运行很可能找不到模型/数据；这是待验证的路径缺陷，不能先假定可用 |

---

## 5. 机器人模型与规划参数

### 5.1 论文模型
- 四旋翼 + 3-DOF 并联 delta 机械臂，3-RSS 构型；整机 9 DoF：机体 6 DoF + delta 末端 3 个平移 DoF。
- 动力学：Newton–Euler；把整机当刚体，机械臂动态按准静态处理；末端外力/力矩进入模型；推力有上下界；机体速度、末端速度、机体角速率、delta 工作空间作为约束。
- 论文明确说明：delta 臂质量只占整机质量的小部分，因此准静态近似；瞬时抓取/撞击的瞬态扰动不建模。

### 5.2 仓库代码参数（`run_in_sim_other.launch` / `misc/*.yaml`）
| 参数 | 值 | 说明 |
|---|---|---|
| `scale` | 1.0 | 几何缩放 |
| `upper_arm` / `UpperArm` | 0.100 m | delta 主动臂长度 |
| `lower_arm` / `LowerArm` | 0.160 m | delta 从动臂长度 |
| `staticR` / `StaticRadius` | 0.08 m | 静平台外接圆半径 |
| `dynar` / `EndEffectorRadius` | 0.025 m | 末端半径 |
| `mass` | 0.98 kg | launch 参数；论文未给出可核对的整机质量数值，不能把它当作论文实测总质量 |
| `BiasArmToBody` | 0.04 m | delta 相对机体的安装偏置 |
| `BoundArmZ` | 0.06 m | 末端 z 向工作空间下界相关参数 |
| `TaskArmZ` | 0.22 m | 任务末端高度相关参数 |
| `VelMax` | 1.0–1.5 m/s | 依任务不同 |
| `ThrustAccMin/Max` | 3.0 / 15.0 | 推力加速度上下界 |
| `BodyRateMax` | 1.5 | 机体角速率上限 |
| `ArmVelMax` | 0.15 m/s | 末端速度上限 |
| `GravAcc` | 9.81 m/s² | 重力 |
| `TotalT` | 20 s | 轨迹总时长参数 |
| `QdIntervals` | 96 | 时间离散段数 |
| `CoordinateNum` | 10 | 优化变量维数相关 |

### 5.3 URDF 审计
- `arm.xacro` 共 10 个 `<joint>`：1 个 fixed + 9 个 revolute。
- 9 个 revolute 中，3 个是主动关节 `m1_1`、`m2_1`、`m3_1`，其余 6 个是初始化/被动关节；主动关节 `limit` 为 `lower=-1.57, upper=1.57, effort=0, velocity=0`。
- 该 URDF 是**显示/初始化模型**，不是带完整惯量与执行器动力学的仿真模型；`body` link 甚至没有 `<inertial>`。因此不能把 URDF 直接当成动力学真值。
- 规划器真正的 delta 运动学在 C++ 中按论文式 (11)–(12) 的闭式/逆解实现，URDF 只用于显示。

---

## 6. 任务与评价指标可复现性

### 6.1 论文展示的技能
论文声称 9 个基本技能：`strike`、`grasp`、`lift`、`press`、`wind`、`write`、`cross`、`push`、`pull`，并用 17 次真实世界实验验证。

### 6.2 仓库实际可运行入口
| 技能 | 配置/入口 | 可复现性 |
|---|---|---|
| grasp | `run_in_sim_grasp.launch` + `misc/grasp.yaml` | 有 |
| strike | `run_in_sim_strike.launch` + `misc/strike.yaml`；IL 用 `IL_guided_*.launch` | 有，但 IL 依赖外部 checkpoint |
| lift | `run_in_sim_other.launch task:=lift` + `misc/lift.yaml` | 有 |
| press | `run_in_sim_other.launch task:=press` + `misc/press.yaml` | 有 |
| write | `run_in_sim_other.launch` 默认 `task=write` + `misc/write.yaml` | 有 |
| push | `run_in_sim_other.launch task:=push` + `misc/push.yaml` | 有 |
| pull | `run_in_sim_other.launch task:=pull` + `misc/pull.yaml` | 有；`tasks.yaml` 的 `pull.num_points=4` 但列了 5 个 `inter_points`。代码 `otherModeInit()` 实际遍历数组长度、**不读 `num_points`**，因此会加载 5 个点；这是配置噪声，不是加载错误，但复现报告必须说明实际用了 5 个 |
| wind | 无对应 YAML/launch | **无公开仿真配置；NOT_AVAILABLE** |
| cross | 无对应 YAML/launch | **无公开仿真配置；NOT_AVAILABLE** |

### 6.3 论文数值的可核对性
- Table I：Active Polyhedron Generation 的 `Utilization Rate`、`Final Cost`、`Distance`。
- Table II：不同 roll 角下 IL 变体的 `success rate`、`final cost`、`jerk`、`iteration time` 等；HTML 抽取的表头有残缺，复现时必须回到 PDF/正式版核对列定义。
- Table III：三种碰撞体积近似方法的三个场景成功率与平均迭代时间。
- 真实世界 9 技能：论文给出定性结果、写字的末端误差中位数 <3 cm、抓取速度接近 3 m/s 等；**没有逐技能完整的规划时间、末端位姿误差、关节轨迹数值表**。
- 对 `lift`、`write`、`pull` 的逐项数值指标：**NOT_REPORTED**。R0.3 不得为它们编造“论文目标值”；只能复现仓库默认配置并报告我们实测的量。

---

## 7. 权重、地图与数据完整性

| 资产 | 状态 | 证据 |
|---|---|---|
| `workspace_probability_weight.pth` | 存在，236,450 bytes；`OrderedDict`，10 个键，匹配 3-64-256-128-64-1 MLP | 主仓库路径 `src/plan/traj_opt/weights/`；PyTorch 可读 |
| `forward_weight.pth` | 存在，44,402 bytes；dict，键为 `model_state_dict` | 主仓库；但当前 `.h/.cc/.cpp` 搜索未发现 `PyTorchForwardModel` 的调用点，标 `UNUSED_OR_INDIRECT` |
| DiT IL checkpoint | 主仓库**不含**；外部 `Polynomial_DiT` 的 `checkpoints/download.py` 从 HuggingFace `dwl1437/Polynomial-DiT` 下载 | HF API 列出 `grasp_checkpoint_latest.pth`、`strike_checkpoint_latest.pth`、`strike_checkpoint_latest_4_points.pth` |
| IL 数据集 | 外部归档含 `datasets/strike_processed.txt`、`grasp_processed.txt`、`strike_saw.txt`、`grasp_saw.txt` | 归档已下载，未逐行核对内容 |
| 地图 | 无栅格地图文件；`map/desk.py`、`map/narrow.py` 程序化生成场景 | 需运行 `setup.sh` 中的 `python ./map/desk.py`；不能声称“地图文件齐全” |
| 预训练模型是否必需 | workspace MLP 在规划代价中被调用；IL checkpoint 只在 `il_guided.py` / `IL_guided_*.launch` 路径需要 | 默认 `run.sh` 的 grasp 不经过 IL；R0.3 先跑非 IL 默认任务 |

外部 IL 仓库归档：`R0/upstream/Polynomial_DiT-main`；codeload zip SHA-256 `74013410D5765B51457033A1D71A6D90A354117435F8E7E77D31F1E9F7F0EA74`。该归档的顶层目录不含 commit SHA，故不能把它记成某个固定 commit；R0.4 使用前必须另取 commit 或固定此归档哈希。

---

## 8. 构建与运行链审计

### 8.1 README 构建链
1. `conda` 创建 Python 3.8 环境；
2. `conda install conda-forge::autodiff`；
3. `pip install -r requirements.txt`；
4. `apt install ros-${ROS_DISTRO}-octomap-ros pybind11-dev python3-pybind11`；
5. 克隆 `Polynomial_DiT` 并下载 checkpoint；
6. `catkin build`；
7. `./shfiles/setup.sh` + `./shfiles/run.sh`。

### 8.2 代码层硬依赖（从 CMake/package.xml 反推）
- ROS：`roscpp`、`rospy`、`std_msgs`、`visualization_msgs`、`nav_msgs`、`sensor_msgs`、`octomap_server`、`octomap_ros`、`jps3d`、`decomp_ros_utils`、`quadrotor_msgs`、`vis_utils`、`message_generation`。
- 系统：Eigen3、Boost（system/filesystem）、octomap、yaml-cpp、pybind11、Python 3 Development、autodiff（CMake package）。
- 运行：PyTorch（嵌入 Python）、NumPy；ROS launch；`rviz` 只在 `rviz.launch/setup.sh` 需要，不是规划器硬依赖。
- 编译标准：C++14；`plan_manage` 额外链接 `pybind11::embed`。

### 8.3 已识别的运行风险
1. **默认仓库不是闭环动力学仿真**：`simulator.xml` 中 `quadrotor_simulator_so3`、`so3_control`、`map_pcl` 全部被注释；`run_in_sim_*.launch` 只启动 `se3_node` + `jps3d`，`display_manager` 仅做可视化。仓库默认“运行”是**轨迹规划器运行**，不是“规划—跟踪—机体动力学”闭环。R0.3 的“轨迹是否成功生成”可以验证；“末端位姿误差/机身姿态跟踪”只能基于规划输出，不能冒充闭环跟踪误差。
2. **IL 路径不一致**：`il.sh` 从仓库根目录运行，但 `il_guided.py` 读 `checkpoints/Polynomial-DiT-local/...` 和 `datasets/...`；需要确认作者期望的工作目录/软链接，否则 IL 复现直接失败。
3. **`conda env create -n am python==3.8` 不是可靠命令**：应按 `conda create -n am python=3.8` 执行并记录实际解析版本。
4. **`catkin build` 依赖 `catkin-tools`**：README 的 `pip install -r requirements.txt` 含 `catkin-tools`，但它与 ROS 的 `catkin` 可能冲突；需在隔离环境验证。
5. **CUDA 11.8 未证实为硬要求**：代码有 CPU fallback；R0.2 先做 CPU-only，只有在 CPU 路径失败且确认是 GPU 缺失时才引入 CUDA。
6. **无自动化指标输出**：需要新增只读订阅/日志脚本，不能把 `roslaunch` 正常退出当作“轨迹成功”。
7. **真实世界实验不可复现**：论文的 17 次实机实验依赖 Jetson/PX4/mocap/delta 伺服；R0 只能做仿真/规划复现，不能宣称实机结果复现。

---

## 9. 依赖与源码完整性核验记录

| 检查 | 结果 |
|---|---|
| 克隆成功 | 是（完整历史，非浅克隆） |
| `git fsck --full` | 无输出/无报错 |
| 工作区干净 | 是 |
| 子模块/LFS | 无 |
| 权重文件存在且非空 | 是；两个 `.pth` 均以 `PK` 开头，PyTorch 2.11.0 可读 |
| 权重与 pinned torch 2.4.1 兼容 | **未验证**；宿主用 2.11.0 仅作格式检查，不能替代目标环境 |
| 依赖安装 | **R0.2 已在隔离环境完成并构建成功**；IL 外部仓库仍未端到端验证 |
| 论文 PDF/HTML 可访问 | 是（arXiv v2 + IEEE 元数据） |
| 官方代码归档可重建 | 是（本地 `git archive` zip，SHA-256 已记录） |

R0.2 的实际结果见 `REPRO_ENVIRONMENT.md`：Ubuntu 20.04.5、ROS Noetic、Python 3.8.10、torch 2.4.1+cpu、`catkin build plan_manage` 成功。该结果只证明“固定 commit 在隔离环境可构建”，不改变本文件的许可证/版本对应结论。

---

## 10. Level 0 判定

按 R0.7：

- `Level 0 = SOURCE_VERIFIED` 要求论文、仓库、关键依赖核实。
- 已核实：论文元数据、实际仓库、commit/tree、源码完整性、权重存在性、任务入口、构建依赖来源。
- **未闭合**：
  1. 无根 `LICENSE`，MIT 声明无法作为授权依据；
  2. 无 tag/release，论文未给 commit，代码与 IEEE 正式版的逐条对应只能靠 README 自述；
  3. IL 外部仓库/路径未完成端到端验证（主仓库非 IL 默认任务已可构建运行）。

**当前判定：`LEVEL_0 = NOT_CERTIFIED`（SOURCE_AVAILABLE）**。R0.2 已完成隔离环境安装与固定 commit 构建，但上述 3 项仍未全部闭合；本文件不把“构建成功”当作 `SOURCE_VERIFIED` 的替代品。

---

## 11. 对 R0.2–R0.6 的硬约束

1. 只用 commit `7ea9a0a4c5a338efee1bf97c7f7e3e638e7d0d5d`；任何改动另建 patch/分支并记录 diff。
2. 使用隔离 Ubuntu 20.04 + ROS Noetic，不动现有 WSL Ubuntu 22.04。
3. 先 CPU-only；CUDA 只有在“CPU 路径确实无法运行且错误可归因于缺 GPU”时才启用。
4. 先跑非 IL 的默认任务；IL 作为 R0.4 的独立分支，不能把 IL 失败归因于规划器整体。
5. `wind`、`cross` 无公开仿真配置，只能标 `NOT_AVAILABLE`，不得用其他任务冒充。
6. `lift`/`write`/`pull` 的论文逐项数值标 `NOT_REPORTED`；只报告仓库默认配置下我们实测的值。
7. 任何结果文件必须标注 `ORIGINAL_CODE_RUN` / `INDEPENDENT_PAPER_REIMPLEMENTATION` / `PLATFORM_TRANSFER` 之一。
