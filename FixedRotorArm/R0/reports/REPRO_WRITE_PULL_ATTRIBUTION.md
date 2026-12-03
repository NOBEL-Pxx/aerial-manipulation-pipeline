# REPRO_WRITE_PULL_ATTRIBUTION — `write`/`pull` 失败归因（R0-DIAG-02 / R0-DIAG-03）

- 日期：2026-11-27（UTC+8）
- 对象：T-RO 2025 *Whole-Body Integrated Motion Planning for Aerial Manipulators*，官方仓库 `https://github.com/SYSU-HILAB/am-planner`，commit `7ea9a0a4c5a338efee1bf97c7f7e3e638e7d0d5d`
- 环境：WSL `am-repro-2004`（Ubuntu 20.04.5，Python 3.8.10，torch 2.4.1+cpu，CPU-only）
- 性质：**失败归因诊断**，不是 R0.3 原始任务通过，也不是 R0.4 消融结果

## 1. 结论（按证据强度排序）

1. **主因不是“任务本身不可行”**。在有限迭代下，`write` 与 `pull` 都能返回端点精确的轨迹（端点误差分别为 `1.35e-15 m` 与 `3.72e-15 m`），且只有小幅速度/角速率/机械臂速度越界；没有出现不可行问题典型的“无解/约束残差爆炸”。目前只能判定“未找到满足全部约束的解”，**不能判定任务不可行，也不能判定任务可行**。
2. **直接机制是终止条件与迭代上限**。`write`/`pull` 的 `misc/*.yaml` 把 `OptRelTol1` 设为 `1.0e-8`（`grasp`/`lift` 为 `1.0e-4`），同时 LBFGS 默认 `max_iterations=0`（无上限）、`g_epsilon=1e-32`（梯度终止基本失效）。因此默认运行没有“何时返回”的硬边界。
3. **`write` 还存在线搜索数值停滞**。限 10000 次迭代时，`write` 不是在 10000 次上限返回，而是在第 7881 次以 `ret=-1004`（`LBFGSERR_MAXIMUMLINESEARCH`）返回；这是线搜索耗尽，不是“CPU 算得慢”。`se3gcopter.h::optimize()` 不检查该返回值，仍继续生成/发布轨迹。
4. **CPU-only 是放大器，不是根因**。实测约 13.2 iter/s（`write` 7881 次 / 594.736 s）与 8.2 iter/s（`pull` 3000 次 / 366.646 s）；CPU 慢会拉长墙钟，但在 `max_iterations=0` 下，慢只意味着“更久不返回”，不能解释“永不返回”。
5. **放宽 `OptRelTol1` 到 `1.0e-4` 能显著缩短返回时间，但不能改善约束满足**。`write` 在 700 次迭代/99.0 s 返回（`ret=1`，`LBFGS_STOP`），`pull` 在 546 次/136.0 s 返回（`ret=1`）；两者仍违反速度、角速率、机械臂速度上限。这说明 `1e-8` 主要造成“长时间不返回”，不是“更高精度就能满足约束”。

## 2. 代码级事实

| 事实 | 证据 |
|---|---|
| LBFGS 默认 `max_iterations=0`、`max_linesearch=60`、`g_epsilon=1e-5`、`past=0`、`delta=1e-5` | `src/plan/traj_opt/include/se3gcopter/lbfgs.h` 的 `_default_param` |
| 作者覆盖 `mem_size=128`、`past=3`、`min_step=1e-32`、`g_epsilon=1e-32`、`s_curv_coeff=0.9`、`delta=OptRelTol1`、`line_search_type=0` | `se3gcopter.h::optimize()` |
| `write`/`pull` 的 `MultiLayerOpt: False`、`OptRelTol1: 1.0e-8`、`OptRelTol2` 不生效 | `src/plan/plan_manage/misc/write.yaml`、`pull.yaml` |
| `grasp`/`lift` 的 `MultiLayerOpt: True`、`OptRelTol1: 1.0e-4` | `misc/grasp.yaml`、`misc/lift.yaml` |
| `optimize()` 记录 `ret1` 但不检查，随后无条件执行 `forwardT/P/PA` 和 `backward`；`multiLayerOpt` 时再执行第二层，同样不检查 `ret2` | `se3gcopter.h` 约 1145–1200 行 |
| 失败返回码枚举：`-1004 = LBFGSERR_MAXIMUMLINESEARCH`，`-1003 = LBFGSERR_MAXIMUMITERATION`，`1 = LBFGS_STOP` | `lbfgs.h` 枚举；诊断打印 `[DIAG] phase1 ret=...` |
| `write` 实际加载 6 个 inter points；`pull` 实际加载 5 个（`tasks.yaml` 的 `num_points: 4` 不被读取） | 运行日志 `Loaded 6/5 inter points` |

`R0-DIAG-02` 只新增可选环境变量 `AM_MAX_ITER`（默认未设置时仍为作者行为 0）与两行 `[DIAG]` 打印；不改变目标函数、约束、权重或任务参数。补丁：`R0/env/patches/r0_diag_02_max_iter_diag.patch`。

## 3. 运行矩阵

| 运行 ID | 任务 | 配置 | 迭代策略 | 结果 |
|---|---|---|---|---|
| `diag_iter10000/write` | `write` | 作者配置，`OptRelTol1=1e-8` | `AM_MAX_ITER=10000` | 返回；`ret=-1004`，`iter=7881`；有轨迹；约束不满足 |
| `diag_tol1e-4/write` | `write` | **仅**把 `OptRelTol1` 改为 `1e-4`（诊断） | `AM_MAX_ITER=10000` | 返回；`ret=1`，`iter=700`；有轨迹；约束不满足 |
| `diag_iter3000/pull` | `pull` | 作者配置，`OptRelTol1=1e-8` | `AM_MAX_ITER=3000` | 返回；`ret=-1003`，`iter=3000`；有轨迹；约束不满足 |
| `diag_tol1e-4/pull` | `pull` | **仅**把 `OptRelTol1` 改为 `1e-4`（诊断） | `AM_MAX_ITER=10000` | 返回；`ret=1`，`iter=546`；有轨迹；约束不满足 |

`diag_iter10000/pull` 在 WSL 发行版重启时被中断，**不作为证据**；未完成标记见 `R0/results/diag/diag_iter10000/pull/ABORTED_WSL_RESTART.txt`。

## 4. 数值结果

### 4.1 `write`（作者配置，限 10000 次）

- 优化耗时：`594736 ms`；脚本起点到轨迹头时间戳：`598.77 s`
- `cost = 1.48986e+07`；19 段；总时长 `9.99102 s`
- 端点误差：`1.35e-15 m`；机械臂末端 `[0,0,-0.06]`
- 机体最大速度：`1.607118 m/s`（上限 `1.5`，**+7.141%**；作者日志 `Maximum Vel: 1.60712`）
- 机体最大加速度：`4.820988 m/s²`；最大 jerk：`18.3949 m/s³`
- 推力加速度：`8.896642–11.998971 m/s²`（上限区间 `[3,15]`，通过）
- 机体最大角速率：`1.556776 rad/s`（上限 `1.5`，**+3.785%**；离线差分平坦性反推）
- 机械臂最大速度：`0.151242 m/s`（上限 `0.15`，**+0.828%**；作者日志 `Arm Maximum Vel: 0.151242`）
- 最近 EE–object 距离：`0.082301 m` @ `6.1722 s`（目标点 `[0,0,0.62]`；不是抓取成功判据）

### 4.2 `write`（仅放宽终止容差到 `1e-4`，诊断）

- 优化耗时：`99035.9 ms`；脚本起点到轨迹头：`103.59 s`
- `cost = 1.71071e+07`；19 段；总时长 `9.12954 s`
- 端点误差：`1.83e-15 m`
- 机体最大速度：`1.600029 m/s`（**+6.669%**）
- 机体最大加速度：`3.666644 m/s²`；最大 jerk：`17.1841 m/s³`
- 推力加速度：`9.187350–11.062363 m/s²`（通过）
- 机体最大角速率：`1.585749 rad/s`（**+5.717%**）
- 机械臂最大速度：`0.152137 m/s`（**+1.424%**）
- 最近 EE–object 距离：`0.081922 m` @ `5.2045 s`

### 4.3 `pull`（作者配置，限 3000 次）

- 优化耗时：`366646 ms`；脚本起点到轨迹头：`370.42 s`
- `cost = 7075.88`；16 段；总时长 `12.2315 s`
- 端点误差：`3.72e-15 m`；机械臂末端 `[0,0,-0.06]`
- 机体最大速度：`1.011047 m/s`（上限 `1.0`，**+1.105%**；作者日志 `Maximum Vel: 1.01105`）
- 机体最大加速度：`2.916465 m/s²`；最大 jerk：`15.2299 m/s³`
- 推力加速度：`9.027424–10.773699 m/s²`（通过）
- 机体最大角速率：`1.507283 rad/s`（**+0.486%**；离线反推）
- 机械臂最大速度：`0.150663 m/s`（**+0.442%**；作者日志 `Arm Maximum Vel: 0.150663`）
- 最近 EE–object 距离：`0.221820 m` @ `7.7639 s`（目标点 `[0,0,0.63]`；不是抓取成功判据）

### 4.4 `pull`（仅放宽终止容差到 `1e-4`，诊断）

- 优化耗时：`135976 ms`；脚本起点到轨迹头：`140.14 s`
- `cost = 8330.54`；16 段；总时长 `12.2884 s`
- 端点误差：`3.88e-15 m`
- 机体最大速度：`1.021179 m/s`（**+2.118%**）
- 机体最大加速度：`2.676192 m/s²`；最大 jerk：`15.7679 m/s³`
- 推力加速度：`8.919502–11.130776 m/s²`（通过）
- 机体最大角速率：`1.515369 rad/s`（**+1.025%**）
- 机械臂最大速度：`0.150836 m/s`（**+0.557%**）
- 最近 EE–object 距离：`0.256458 m` @ `6.9158 s`

## 5. 归因边界

| 假设 | 判定 | 依据 |
|---|---|---|
| CPU 预算不足 | **部分成立，非根因** | CPU-only 速率约 8–13 iter/s；但默认 `max_iterations=0`，慢只是延长墙钟。限迭代后 99–595 s 可返回 |
| 优化器不返回 | **成立，但机制明确** | 默认无上限 + `OptRelTol1=1e-8` + `g_epsilon=1e-32`；`write` 在限 10000 时又以 `-1004` 线搜索失败返回；`pull` 在 3000 时以 `-1003` 上限返回 |
| 任务本身不可行 | **未证实，不能下此结论** | 两任务均返回端点精确轨迹；越界幅度 `0.44%–7.14%`；`pull` 的 `cost` 已降到 `7.1e3`；没有约束不可满足的证明 |
| 第一层/第二层优化 | **不适用于 `write`/`pull`** | 两者 `MultiLayerOpt: False`，只跑第一层；`grasp`/`lift` 才是两层 |

**可下的结论**：`write`/`pull` 的默认失败是“终止条件过严 + 无迭代上限 + 忽略返回码 + CPU-only 慢”的叠加；`write` 额外有“线搜索耗尽”这一数值停滞。不能把失败归因于单一 CPU 预算，也不能宣称任务不可行。有限迭代得到的轨迹均未满足作者配置的全部运动学/动力学上限，因此 **Level 1 `ORIGINAL_CODE_RUNNING` 仍不成立**。

## 6. 对 R0.4 的门控

- R0.4 消融**不启动**。`write`/`pull` 尚无“作者原配置 + 可接受时间 + 全部约束满足”的原始运行。
- 若要让 `write`/`pull` 进入 R0.3 通过集，必须新增一个**明确标注为非原始配置**的诊断/修复分支（例如给 LBFGS 加硬上限、检查 `ret` 并拒绝发布、或调整 `OptRelTol1`），并在报告中与作者原配置分开列示；不能把该分支结果写成 `ORIGINAL_CODE_RUNNING`。
- 当前可用于 R0.4 的原始基线仍只有 `grasp` 与 `lift`；`write`/`pull` 只能作为 `DIAGNOSTIC_ONLY` 证据，不能作为消融基线。

## 7. 复现入口与产物

- 诊断脚本：`R0/env/run_diag_task.sh`（不动 `R0/results/original`，输出到 `R0/results/diag/<tag>/<task>`）
- 代码补丁：`R0/env/patches/r0_diag_02_max_iter_diag.patch`
- 轨迹评估：`R0/analysis/eval_task_traj.py`，通过 `R0_RESULT_DIR` 指向诊断目录
- 结果目录：
  - `R0/results/diag/diag_iter10000/write/`
  - `R0/results/diag/diag_tol1e-4/write/`
  - `R0/results/diag/diag_iter3000/pull/`
  - `R0/results/diag/diag_tol1e-4/pull/`
- 临时修改已恢复：`write.yaml`/`pull.yaml` 的 `OptRelTol1` 均回到 `1.0e-8`；WSL `git diff --stat` 仅剩 `workspace_model.h`（R0-COMPAT-01）与 `se3gcopter.h`（R0-DIAG-02）。
