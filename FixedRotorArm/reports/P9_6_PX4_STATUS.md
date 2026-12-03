# P9.6 PX4 / Gazebo 原生基线状态

**阶段状态：完成“可安装性/环境审计”，未启动原生 SITL；`PX4_NATIVE_BASELINE=false`；`certified=false`。**

## 1. 官方预编译包核查

PX4 官方文档 `https://docs.px4.io/main/en/simulation/px4_sitl_prebuilt_packages` 说明：

- `px4`（SIH）`.deb`，约 10 MB；
- `px4-gazebo`（Gazebo Harmonic）`.deb`，约 30 MB；
- 目标平台为 Ubuntu 22.04/24.04，amd64 和 arm64；
- `.deb` 与 Docker 镜像按 PX4 版本发布，稳定版和预发布版都在 Releases 页面。

实际核查结果与文档不一致：

- `v1.18.0` release assets 分页共 **453** 个；未找到 `px4-gazebo_*.deb`，也未找到 amd64 的 `px4_*.deb`；
- `v1.18.0` 的 expanded assets 页面只出现 `px4_1.18.0_arm64.deb` 与 `voxl-px4_1.18.0_arm64.deb`；
- `v1.17.0` release assets 共 **211** 个，其中没有 `.deb`；
- 直接猜测常见命名 `px4-gazebo_1.18.0-1_amd64.deb` 等返回 HTTP 404。

因此，本轮无法安装官方 amd64 `px4-gazebo` 预编译包，也不能据此声称“已优先使用官方包”。这是发布资产缺失/不可见的问题，不是 PX4 飞行失败。

## 2. WSL 环境

当前 WSL：

- 发行版：`Ubuntu`；
- 架构：`x86_64`；
- `docker`：不存在；
- `snap`：不存在；
- `apt-cache search '^px4'`：0 条；
- Gazebo：`gz sim 8.15.0` 可用；
- `/root/PX4-Autopilot`：不存在；
- 未启动任何 PX4 原生进程。

Docker Hub 的 `px4io/px4-sitl` 方案也未执行：WSL 内 Docker Hub registry 网络不可达，且没有 Docker daemon。Python 环境探测返回 `Network is unreachable`，不是认证或镜像标签问题。

## 3. 未运行项

以下全部**未执行**，不能写成结果：

- 标准 X500 起飞与悬停；
- 姿态跟踪；
- 位置跟踪；
- 执行器饱和诊断；
- 带机械臂模型的自由基座反作用验证；
- PX4 原生 SITL 与 MuJoCo 的跨平台对照。

`PX4_NATIVE_BASELINE=false`，所以 P9 的任何 MuJoCo 结论都不能包装成 PX4 原生或实机性能。

## 4. 结论

1. 官方预编译 `px4-gazebo` 的 amd64 `.deb` 在已检查的稳定 release 资产中不可得；WSL 也没有 Docker/snap 作为替代通道。
2. 没有完成无机械臂 X500 原生飞行基线，因此不能给出 PX4 侧的起飞、悬停、姿态、位置或饱和数据。
3. 本轮保留 MuJoCo 原型与 PX4 原生两套结果分离：MuJoCo 结果只标注 MuJoCo，PX4 侧状态明确为未启动。
4. 后续若要补 PX4 原生基线，需要另找可用的 amd64 包/容器通道，或完成一次可复现的源码构建；本轮不把“未安装”当作“PX4 不可行”。

## 5. 复现

- 状态：`reports/P9_6_PX4_STATUS.json`
- 环境探测：`src/px4_env_probe.sh`
- 资产检索辅助脚本：`src/px4_find_deb.py`、`src/px4_find_deb_html.py`
- 官方文档：`https://docs.px4.io/main/en/simulation/px4_sitl_prebuilt_packages`
- v1.18.0 release：`https://github.com/PX4/PX4-Autopilot/releases/tag/v1.18.0`
