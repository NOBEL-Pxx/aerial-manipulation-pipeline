# REPRO_ENVIRONMENT — R0.2 隔离原生环境与构建记录

- 记录时间：2026-11-27（UTC+8）
- 阶段结论：**R0.2 环境已建立、固定 commit 已成功构建**；`write`/`pull` 在 CPU-only 下未完成，见 `REPRO_ORIGINAL_RESULTS.md`。
- 证据类型：全部为 **ORIGINAL_CODE_RUN** 的环境准备，不含独立实现或迁移代码。

---

## 1. 隔离策略

| 项目 | 内容 |
|---|---|
| 宿主 | Windows，设备 `CHINAMI-5SLNBJH`，PowerShell 7.6.4 |
| Docker | 未安装，因此不使用容器 |
| 已有 WSL 发行版 | `Ubuntu` 22.04；**未修改、未覆盖** |
| 复现发行版 | 新建 `am-repro-2004`，Ubuntu 20.04.5，root，WSL2 |
| 内核 | `6.18.58.1-microsoft-standard-WSL2` |
| 导入根目录 | `R0/wsl/am-repro-2004` |
| rootfs | `R0/wsl/ubuntu-20.04-base.tar.gz`，27,763,108 bytes |
| rootfs SHA-256 | `60E216B60947653DC8989BE3821380268315B99B2959C29882781541BFE5A426` |

选择 Ubuntu 20.04 的原因：ROS Noetic 的官方目标是 Ubuntu 20.04 + Python 3.8；直接在 22.04 上装 Noetic 会引入 Python/ABI 风险，且会污染现有环境。

导入命令（实际使用，路径按本机固定）：

```powershell
wsl --import am-repro-2004 "C:\Users\Administrator\Documents\ChatGPT\青苗计划\FixedRotorArm\R0\wsl\am-repro-2004" "C:\Users\Administrator\Documents\ChatGPT\青苗计划\FixedRotorArm\R0\wsl\ubuntu-20.04-base.tar.gz" --version 2
```

---

## 2. 版本清单

| 组件 | 版本/来源 |
|---|---|
| OS | Ubuntu 20.04.5 LTS |
| Python | 3.8.10（系统 `/usr/bin/python3.8`） |
| pip | 20.0.2 |
| CMake | 3.16.3 |
| g++ | 9.4.0 |
| Git | 2.25.1 |
| Eigen3 | 系统包 `libeigen3-dev` |
| Boost | 1.71（系统包） |
| octomap / yaml-cpp | 系统包 |
| ROS | Noetic，`ros-noetic-ros-base` + `pcl-ros` + `octomap-server` + `rviz` |
| autodiff | 源码编译，commit `b0a4feff5b2a61262e94305452ac53369fe35e75`，安装前缀 `/usr/local` |
| PyTorch | `torch==2.4.1+cpu` |
| TorchVision | `torchvision==0.19.1+cpu` |
| NumPy | 1.24.4 |
| catkin_pkg | 1.0.0 |
| catkin_tools | 0.9.4 |
| rospkg | 1.6.0 |
| empy | 3.3.4 |
| PyYAML | 6.0.2 |
| transforms3d | 0.4.2 |
| CUDA | `torch.cuda.is_available() == False`；未安装 CUDA 版 PyTorch |

硬件侧可见 `NVIDIA GeForce RTX 5070 Ti`（16,303 MiB，驱动 610.57.01，CUDA UMD 13.3），但 **R0.2/R0.3 未使用 GPU**。原因：Blackwell sm_120 与 `torch 2.4.1+cu118` 的预编译 kernel 不兼容；在没有验证可用 CUDA 轮子前，不把 GPU 当作硬要求。

---

## 3. 安装与构建命令

安装脚本在 `R0/env/`，日志在 `R0/logs/`。关键命令如下（均通过 `wsl -d am-repro-2004` 执行）：

```bash
# 1) 基础包
apt-get update
apt-get install -y build-essential cmake git python3.8 python3.8-dev python3-pip \
  libeigen3-dev libboost-all-dev liboctomap-dev libyaml-cpp-dev pybind11-dev \
  python3-pybind11 lsb-release curl gnupg

# 2) ROS Noetic
bash /mnt/c/.../R0/env/setup_ros_noetic.sh

# 3) autodiff
git clone https://github.com/autodiff/autodiff.git /root/autodiff
cd /root/autodiff && cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX=/usr/local
cmake --build build -j"$(nproc)"
cmake --install build

# 4) Python 依赖
python3.8 -m pip install torch==2.4.1+cpu torchvision==0.19.1+cpu \
  --extra-index-url https://download.pytorch.org/whl/cpu
python3.8 -m pip install -r /root/am-planner/requirements.txt
python3.8 -m pip install transforms3d

# 5) catkin 构建
cd /root/am-planner
catkin build plan_manage \
  --cmake-args -DCMAKE_BUILD_TYPE=Release \
               -DPYTHON_EXECUTABLE=/usr/bin/python3.8
```

日志与结果：

| 日志 | 结果 |
|---|---|
| `R0/logs/r02_apt_base.log` | `EXIT=True` |
| `R0/logs/r02_autodiff.log` | `EXIT=True` |
| `R0/logs/r02_pip.log` | `EXIT=True` |
| `R0/logs/r02_ros_noetic.log` | ROS Noetic 安装完成，`EXIT=True` |
| `R0/logs/r02_rviz_install.log` | 安装 `ros-noetic-rviz` |
| `R0/logs/r02_check_env.log` | `ROS_DISTRO=noetic`、`catkin_pkg 1.0.0`、`torch 2.4.1+cpu` |
| `R0/logs/r02_catkin_build.log` | **All 9 packages succeeded**；`Warnings: 2 packages succeeded with warnings`；`CATKIN_BUILD_EXIT=0` |

构建警告是可读性问题，不是失败：`traj_opt` 有 `%d` 与 `size_type` 格式不匹配、符号比较、未使用变量；`plan_manage` 有符号比较警告。未发现链接失败或缺失目标。

---

## 4. ROS 源与密钥问题

`packages.ros.org` 的旧 key `F42ED6FBAB17C654` 报 `EXPKEYSIG`；从 `raw.githubusercontent.com` 下载 `ros.asc` 被连接重置。最终从 `keyserver.ubuntu.com` 取到更新公钥：

- fingerprint：`C1CF6E31E6BADE8868B172B4F42ED6FBAB17C654`
- 到期：2030-06-01
- 保存：`R0/env/ros.asc`，3329 bytes
- 安装：`gpg --dearmor` 写入 `/usr/share/keyrings/ros-archive-keyring.gpg`

之后 `apt-get update` 正常命中 ROS 源。该问题是网络/密钥过期，不是源码问题。

---

## 5. 仓库落位与行尾修正

Windows 侧完整 clone：

```text
R0/upstream/am-planner
HEAD = 7ea9a0a4c5a338efee1bf97c7f7e3e638e7d0d5d
tree = 4d142fe7d965f25256585a3292018fe792b9d1b5
```

仓库复制到 WSL 内部 `/root/am-planner`。Windows clone 的 working tree 是 CRLF，WSL 内 `git status` 初始看到 577 个文件“修改”；执行：

```bash
git config core.autocrlf false
git checkout -- .
```

恢复 LF 后 `git status` 干净，HEAD/tree 不变。该问题只影响行尾，不改变内容哈希之外的版本状态。

WSL 内 `git fsck` 有一条 `.git/objects/pack/*.rev` garbage 警告；这是旧 WSL Git 对 `.rev` 支持的问题，不是源码缺失。Windows clone 的 `git fsck --full` 无报错。

---

## 6. 关键兼容补丁 R0-COMPAT-01

首次 `lift` 时 `se3_node` 立即 abort，日志关键行：

```text
[Workspace_Model_H]: Error initializing workspace probability model:
RuntimeError: Attempting to deserialize object on a CUDA device but
torch.cuda.is_available() is False...
```

根因：`workspace_model.h` 把 `torch.load` 的 `map_location` 以 `py::dict(py::arg("map_location") = device)` 作为位置参数传入。Python 将 dict 当作 `map_location` 映射表，而不是映射到 CPU 的字符串；权重在 CUDA 上保存，CPU-only 环境反序列化失败。

最小补丁：

```diff
-          py::dict(py::arg("map_location") = device));
+          device);
```

补丁文件：`R0/env/patches/r0_compat_01_workspace_load_cpu.patch`。WSL 内 `git diff` 仅 1 行增、1 行删。

该补丁**只修权重加载兼容性**，不改模型结构、任务参数、约束、优化目标或权重数值。补丁后 CPU 路径可加载 `workspace_probability_weight.pth` 并与 `torch 2.4.1+cpu` 配合运行。`lift` 与 `grasp` 的轨迹均在该补丁下产生。

### 6.1 诊断补丁 R0-DIAG-02（非原始复现配置）

为定位 `write`/`pull` 的非返回原因，另加可选的 LBFGS 硬迭代上限与返回码打印：

- 环境变量 `AM_MAX_ITER`：设置 `lbfgs_params_.max_iterations`；未设置时保持作者默认 `0`（无上限）。
- 打印 `[DIAG] phase1 ret=... iter=... fx=... max_iter=...`；`multiLayerOpt` 时同样打印 phase2。
- 不改目标函数、约束、权重、任务参数；只影响诊断运行。
- 补丁文件：`R0/env/patches/r0_diag_02_max_iter_diag.patch`（15 行新增）；WSL 构建日志 `/root/r0_diag_build.log`。
- 用该补丁得到的结果见 `REPRO_WRITE_PULL_ATTRIBUTION.md`，不得标为 `ORIGINAL_CODE_RUNNING`。

---

## 7. CUDA 是否硬要求

结论：**不是**。证据：

1. `workspace_model.h` 有 `device = cuda.is_available() ? "cuda" : "cpu"` 分支。
2. 修正 `map_location` 后，CPU-only 能加载 workspace 权重并完成 `lift`、`grasp` 规划。
3. `forward_weight.pth` 在主仓库 `.h/.cc/.cpp` 中未找到 `PyTorchForwardModel` 调用点，当前默认规划链不依赖它。
4. 未验证的是 IL 分支：`Polynomial_DiT` 的外部 checkpoint 是否只能在 GPU 上加载/推理尚未端到端确认。

因此本阶段把 CUDA 11.8 记为“README 推荐、非当前默认路径硬要求”；不把 GPU 缺失作为 `write`/`pull` 未完成的唯一解释，也不把 CPU 成功外推到 IL 分支。

---

## 8. 运行入口

| 脚本 | 用途 |
|---|---|
| `R0/env/run_author_task.sh <task> <timeout>` | `run_in_sim_other.launch task:=...`，用于 lift/write/pull |
| `R0/env/run_author_launch.sh <tag> <launch> <timeout>` | 任意 launch，用于 grasp |
| `R0/env/check_env.sh` | 环境版本检查 |
| `R0/env/build_am_planner.sh` | catkin 构建，日志重定向 |
| `R0/env/normalize_patch.sh` | Windows CRLF 补丁归一为 LF |

`run_author_task.sh` 的采集机制有缺陷：`rostopic echo -n 1` 收到消息后不一定立即退出，`trajectory_arrival_epoch.txt` 会被拖到 timeout，不能作为规划耗时；本报告改用 `/trajectory` header stamp 减 `start_epoch.txt` 计算 wall-clock，并明确它不是论文“规划时间”的同一定义。

`timeout` 只杀 `roslaunch` 父进程，`se3_node` 子进程可能残留并继续占 CPU。脚本末尾有 `pkill`，但脚本自身被工具超时杀掉时不会执行；实际运行后需检查并手动清理。已记录为 `R0-F17`。

---

## 9. 数据与产物位置

- 原始 clone：`R0/upstream/am-planner`
- 官方归档：`R0/upstream/am-planner-7ea9a0a.zip`，SHA-256 `D3FFB8E5B1C760FBF931F093E07E22B088CA8E9CC3F1B5373B6693CE3BF731DA`
- 外部 IL 归档：`R0/upstream/Polynomial_DiT-main`
- 补丁：`R0/env/patches/r0_compat_01_workspace_load_cpu.patch`
- 原始运行结果：`R0/results/original/{grasp,lift,write,pull}`
- 离线轨迹指标：`R0/results/analysis/{grasp,lift}_metrics.json`、`{grasp,lift}_timeseries.csv`
- 分析脚本：`R0/analysis/eval_task_traj.py`

---

## 10. 环境限制

1. 没有闭环动力学仿真：作者 `simulator.xml` 中 `quadrotor_simulator_so3`、`so3_control`、`map_pcl` 被注释，默认 launch 只启动规划器与可视化。
2. 没有真实硬件、mocap、delta 伺服：论文实机实验不可在 R0 复现。
3. 没有 CUDA 版 PyTorch：CPU-only；GPU 可见但未启用。
4. 没有 IL checkpoint：主仓库两个 `.pth` 是 workspace/forward 网络，不是 DiT IL checkpoint。
5. 没有 `write`/`pull` 收敛：不是环境安装失败，而是优化器在 CPU 路径长时间不返回；详见失败台账。

---

## 11. R0.4 Table I 额外环境资产

- 新增 launch：`R0/env/launch/grasp_tilt20.launch`、`grasp_tilt30.launch`、`grasp_tilt40.launch`、`grasp_tilt20_ablated.launch`、`grasp_tilt20_ablated030.launch`、`grasp_tilt20_ablated035.launch`
- 新增运行脚本：`R0/env/run_table1_scene.sh`、`R0/env/run_table1_scene_ablated.sh`
- 新增采集/评估脚本：`R0/analysis/capture_planner_geometry.py`、`R0/analysis/table1_utilization.py`、`R0/analysis/audit_continuous_time.py`
- 消融补丁：`R0/env/patches/apply_table1_ablated.py`；应用对象是独立副本 `/root/am-planner-ablated`，不是作者仓库 `/root/am-planner`
- 消融副本构建：`catkin clean -b -y` 后 `catkin build plan_manage`，9 包成功；顶层 `devel/lib/se3_node`、`devel/lib/libse3_planner.so` 已用实际文件覆盖，避免软链回原仓库
- 结果：`R0/results/table1/{tilt20,tilt30,tilt40}`、`R0/results/table1_ablated/{tilt20_ablated,tilt20_ablated030,tilt20_ablated035}`
- 本阶段没有新增 GPU 依赖，也没有启动闭环控制器；所有 Table I 运行仍是 `PLANNER_ONLY`。
