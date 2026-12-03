# R2 PAC 环境审计（Stage 1）

日期：2026-11-28  
目标：在不改动 PAC 方法的前提下，让作者仓库在 Windows 主机上真实运行。

## 1. 结论

Windows 原生不能按官方 `pixi run setup` 运行，因为 `pixi.toml` 只声明 `linux-64`、`osx-64`、`osx-arm64`，且 Windows 主机没有安装 `pixi`。本次在 WSL2 `am-repro-2004` 内建立隔离环境，使用 micromamba 而不是 pixi。该处理属于**平台兼容层**，没有修改控制器、模型或任务。

## 2. 主机与 WSL

| 项 | 值 |
|---|---|
| 主机 | `CHINAMI-5SLNBJH`，Windows，PowerShell 7.6.4 |
| WSL 发行版 | `am-repro-2004` |
| 发行版版本 | Ubuntu 20.04.5 LTS (Focal Fossa) |
| 内核 | `Linux 6.18.58.1-microsoft-standard-WSL2` |
| 架构 | x86_64 |
| CPU 逻辑核 | 32 |
| 内存 | 31 GiB |
| WSL 项目软链接 | `/root/r2/pac` → `.../R2/pac_official/source`；`/root/r2/r2root` → `.../R2/pac_official` |

WSL 对含中文的 Windows 路径存在 `cd` 后 `$PWD` 不更新、`pwd -P` 返回空的问题。所有构建与运行都通过 ASCII 软链接或静态绝对路径完成，未依赖 `$PWD`。这一步不是方法修复。

## 3. Python 环境

micromamba `2.10.0`，环境前缀 `/root/r2/env`。

| 包 | 版本 |
|---|---|
| Python | 3.12.16 |
| NumPy | 2.2.6 |
| SciPy | 1.18.1 |
| CasADi | 3.7.2 |
| MuJoCo | 3.3.7 |
| acados_template | 0.5.1 |
| Matplotlib | 3.11.2 |
| SciencePlots | 2.2.2 |
| imageio | 2.38.2 |
| PyOpenGL | 3.1.10 |

## 4. acados 构建

| 项 | 值 |
|---|---|
| commit | `0aff8c2dc26f00136e006408a30b224fb53a0617` |
| 构建选项 | `ACADOS_WITH_QPOASES=OFF`、`ACADOS_WITH_OSQP=OFF` |
| 编译器 | gcc 9.4.0 |
| CMake | 3.16.3 |
| 官方 pixi 要求 | CMake >= 3.20 |
| 安装位置 | `.../source/3rd_party/acados` |
| 产物 | `lib/libacados.so`、`libblasfeo.so`、`libhpipm.so`、`bin/t_renderer` |
| solver | `SQP_RTI` + `PARTIAL_CONDENSING_HPIPM`，`GAUSS_NEWTON` |

**残余风险**：CMake 3.16.3 低于 `pixi.toml` 声明的 3.20。构建和运行成功，但这与作者声明的构建工具下限不一致，不能宣称环境完全等同官方。该风险不影响本次已得到的动力学结果，但若后续出现 acados 重建异常，应先升级 CMake。

首次构建曾因 WSL 中文路径把 acados 安装到错误前缀 `C:\Users\Administrator\Doubao\chats\2026-11-28`。已用显式 `-DCMAKE_INSTALL_PREFIX=/root/r2/pac/3rd_party/acados` 重新安装到源码树。错误前缀下的 `include/`、`lib/` 残留未清理；在确认不属于用户文件前不删除。

## 5. 无头渲染

官方入口在 `finally` 中等待 viewer 窗口关闭。Xvfb 下用 `xdotool windowclose` 关闭会触发 `X Error BadDrawable`，进程被 X 杀死，无法保存正式日志。第一次该路径失败已记录为环境失败，不是 PAC 方法失败。

正式运行将 `mujoco.viewer.launch_passive` 替换为 no-op viewer，保留 `mj_step`、控制循环、日志与视频渲染。视频使用 `MUJOCO_GL=egl`，生成 1920×1080 MP4。

## 6. 复现命令

```bash
# 环境已存在时，两次原始运行的实际入口
cd /root/r2/r2root/original_runs/run_01_example4
MUJOCO_GL=egl /root/r2/env/bin/python pac_example4_headless.py

cd /root/r2/r2root/original_runs/run_02_example4_status
MUJOCO_GL=egl /root/r2/env/bin/python pac_example4_status.py
```

官方原始入口是 `printf "4\n" | python pac_standalone.py`；无头包装只替换 viewer，不改变该入口调用的 `example_fiberthex_interaction()`。

## 7. 环境等级

- 依赖版本可追溯：是。
- 与官方 pixi 环境逐位一致：否。
- 方法核心是否被环境改动：否。
- 是否可作为 `OFFICIAL_AUTHOR_REPO_CODE_RUN`：是，但必须同时标注 WSL/micromamba/无头 viewer 三项环境偏差。
