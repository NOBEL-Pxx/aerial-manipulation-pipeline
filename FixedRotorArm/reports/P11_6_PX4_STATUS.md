# P11.6 PX4/Gazebo 独立轨道状态

**结论：`PX4_NATIVE_BASELINE=false` 继续成立。P11 没有启动新的 PX4 原生 SITL；本阶段 MuJoCo 动力学与接触结果不能称为 PX4 原生验证。**

## 1. 状态

- 平台：MuJoCo 3.12.0 原型，无 PX4 原生 SITL、无 Gazebo 飞行闭环、无硬件。
- P11 未因 PX4 下载失败阻断 P11.1–P11.5。
- P11 未尝试新的 PX4 安装或飞行；`p11_px4_attempted=false`。

## 2. 已知阻塞（沿用 P9.6）

- 文档所述 amd64 `px4` / `px4-gazebo` `.deb` 在检查的 stable release 资产中不存在，只暴露 arm64 包。
- WSL Ubuntu x86_64 无 Docker daemon/client，Docker Hub 不可达。
- PX4 源码树不存在，未做新源码构建。

## 3. 未运行项

- X500 起飞/悬停；
- 姿态/位置跟踪；
- PX4 执行器饱和诊断；
- 带机械臂自由基座反作用测试。

## 4. 解释边界

PX4 未运行是打包/环境限制，不是 PX4 飞行失败证据。P11 的所有 MuJoCo 结果都是本地原型结果，不得写成 PX4 原生验证或硬件性能。

**产物：** `reports/P11_6_PX4_STATUS.json`；上游状态：`reports/P9_6_PX4_STATUS.json`。
