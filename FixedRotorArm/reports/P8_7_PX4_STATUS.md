# P8.7｜PX4/Gazebo 并行推进状态

**状态：** Gazebo 可用；PX4 原生 SITL 尚未完成。`PX4_NATIVE_BASELINE=false`。  
**边界：** 本文件只报告原生平台部署状态，不把 MuJoCo PX4-like 控制器结果混称为 PX4 原生结果。

## 1. Gazebo

- 包：`gz-harmonic`，`Status: install ok installed`，版本 `1.0.0-1~jammy`；
- `gz sim --versions` 返回 `8.15.0`；
- 可执行文件：`/usr/bin/gz`；
- 环境：WSL Ubuntu 22.04.5 LTS，root，约 930 GB 可用。

## 2. PX4 源码

- 目标目录：`/root/PX4-Autopilot`；
- 浅克隆在 `gitclone.com` 镜像上停滞在约 `49 MB`，只有部分 `.git` 对象，未检出源码树；`CMakeLists.txt` 不存在；
- `git rev-parse --verify HEAD` 返回 `fatal: Needed a single revision`，说明浅克隆尚未形成有效 HEAD；
- 已停止卡住的克隆进程；GitHub 直连 `git clone` 仍报 `GnuTLS recv error (-54)`/`early EOF`；
- 改用 `codeload.github.com` tarball 回退；连接可建立，但实测吞吐约 `56 KB/s`，下载在 `24 MB` 处停止，未得到完整源码包；
- 因此当前不能执行 `make px4_sitl`，也没有完成无机械臂标准四旋翼的悬停/姿态/位置跟踪基线。

## 3. 未完成项

- PX4 原生无机械臂 SITL 悬停；
- PX4 原生姿态控制；
- PX4 原生位置跟踪；
- 机械臂及机身反作用模型接入；
- PX4 原生基线报告（必须与 MuJoCo 分开）。

## 4. 结论

当前只能报告“Gazebo 已安装、PX4 源码克隆未完成”；不能报告任何 PX4 原生成功数字。`PX4_NATIVE_BASELINE=false` 保持不变。P8 的机理诊断不受此阻塞，但 P7.6 的成熟基线缺口仍未关闭。
