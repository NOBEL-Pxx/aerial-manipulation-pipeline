# Physical AI 补实验交接（2026-11-19）

接手对象：下一位编码与分析 agent。本件交接本轮审稿核查与补实验，不代表项目所有历史支线都已完成。

## 1. 先读这段：结论与下一步

本轮已经完成 **3 种障碍 × 3 种回退，共 9 次 GUI 物理仿真**，并保存冻结源码、配置、历史地图增量、逐次查询、接触统计和轨迹。

最重要的结果有两个：

1. 原接触日志最多保存 200 条，不能将 200 当真实总接触次数。本轮两组碰撞均为 **374 个接触 poll 帧，累计 6.2333 秒**。
2. 新受约束回退保留监督且不进入未知空间，但三种障碍条件均在起点附近停止，任务全部未完成。这是明确的可用性负结果，**不是已验证的新安全方法**。

**接下来先查清起点附近自由域为何补不全。** 从当时深度、相机位姿、近裁剪、自遮挡和体素采样入手，再设计可验证的观测动作。不要直接降低门限或将未知改为空闲以获得成功数字。

第二套安全门盲故障注入、48 体素闭环干预、scope/cadence 的有效分离仍未完成，不能写成已经补齐审稿要求。

## 2. 环境、目录与用户要求

- 当前项目根：`C:\Users\Administrator\Documents\ChatGPT\青苗计划`
- 旧项目根：`C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat`
- Python：`D:\Software\Miniconda3\envs\vla\python.exe`
- Isaac Sim 6.2 / Isaac Lab 3；Windows PowerShell；RTX 5070 Ti 16 GB。
- 当前安装资产：`C:\Users\Administrator\Documents\ChatGPT\青苗计划\assets\mounted_arl_so101_down_yaw_m90_candidate.usda`
- 校园资产：`C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat\campus\lzu_yuzhong_v3.usd`
- 用户已确认机械臂 90° 安装方向。不得擅自回到旧方向。
- 仿真界面用英文；每次工程推进须打开可视化供用户确认。离线统计不能代替可视化验收。
- 使用 edit/write/apply_patch 修改代码，禁止 PowerShell 字符串替换 `.py`。
- 控制周期显式 `dt=1/60`；不改变姿态增益、CoM 前馈或资产来美化本轮指标。
- 键盘保留方向键平移、Ctrl+↑/↓ 升降、F8 接管、Enter 恢复，以及面板按钮。
- 项目大量文件在 git 中未跟踪，不能依赖 git diff 还原历史；禁止清理或 reset 整个工作区。
- 本轮观察到其他任务在训练 YOLO，占用大量 GPU。不得终止无关任务；运行前重新核对 GPU/进程。

## 3. 研究背景与证据边界

用户提供《Physical_AI》严格审稿意见后要求“补实验”。当前桌面 PDF 与盘上稿件对应关系已核对：

- `C:\Users\Administrator\Desktop\Physical_AI.pdf`
- `C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.pdf`
- 两者 SHA256 均为 `E6A3A22FE30C170C3007C9D5902EAE0B07BE2C9B5DD547F39B7B6165ACC1F4E0`，9 页。

主要问题：短观测管道授权长航段、unknown 时回退关闭检查器、提前停止/关闭监督掩盖 scope 与重新认证因素；旧接触统计存在截断；旧 48 体素判决重放依赖最终地图，不能自动视为历史时刻因果证据。

本轮核查文档：

- `C:\Users\Administrator\Documents\ChatGPT\青苗计划\research\项目与Physical_AI深入核查_2026-11-19.md`
- `C:\Users\Administrator\Documents\ChatGPT\青苗计划\research\第十一轮审稿处置与证据边界_2026-11-19.md`
- `C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\audit_contact_provenance.py`
- `C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\contact_provenance_2026-11-19.json`

**尚未定位旧稿接触表从 1/4 改成 4/4 的具体旧提取脚本与变更链。** 新统计证明截断机制，但不能追补旧日志未保存的数据，也不能声称旧运行同样是 374 帧。

## 4. 本轮代码改动

所有下列相对路径均相对于当前项目根。

### collision_probe.py

兼容旧 `events` 最多 200 条、旧 `contact_events=len(events)`；新增不受列表截断影响的统计：

- `total_sensor_contact_records`
- `unique_contact_poll_frames`
- `contact_active_duration_s`（接触 poll 帧数 / 60）
- `first_contact_frame` / `last_contact_frame`
- `stored_records` / `records_truncated`
- `max_net_force_L2_N`
- `force_metric` / `position_semantics`

原指标为净力 L1 范数，新增 L2 净力范数。二者都不是接触法向力。记录位置是机体 root，不是接触点。跨多传感器统计时，sensor records 与接触帧数也不能混为一谈。

### guarded_inspection.py（新增）

`guarded_motion_evidence` 对短段采样包络做地图查询：

- 体素 0.75 m，采样半径 0.55 m，参考速度上限 0.5 m/s。
- 假定延迟 0.4 s、减速度 1.5 m/s²；速度取实际速度与 0.5 的较大值。
- 制动距离 `v*0.4+v²/(2*1.5)`；前向检查长度为 `min(目标距离,0.6+制动距离)`。
- 约 0.2 m 中心线采样，叠加 xyz 各 ±radius/0 的 27 个偏移并去重。
- 任一 occupied → blocked；无 occupied 但有 unknown → undecidable；全 free 才 clear。

**这只是离散地图条件检查，未证明连续扫掠体、动力学不变集或备用控制器安全。** 不得称“认证安全回退”。

### campus_inspection.py

- `WM_GUARDED=1` 启用受约束回退，默认关闭。
- `WM_EVIDENCE=1` 写 `evidence.jsonl`，已有日志时拒绝覆盖。
- 每次融合后写 map_delta（free/occupied 增删），查询写入顺序、位置和参数。
- guarded 在发运动指令前检查；约每 24 tick 重观测，拒绝时增加四个方向观测。
- 无授权保持位置，等待 180 帧后 halt；允许时参考以 0.5/60 m 每步移动。
- guarded 的返航段也监督；起飞及最后下降沿用原例程，不能声称全程受新规则保护。
- 旧 stop/disable 路径仍保留。

### 新实验与评分脚本

- `r3_collision_inject_20261115/run_guarded_experiments.py`
- `r3_collision_inject_20261115/score_guarded_experiments.py`
- 预登记：`research/受约束回退实验预登记_2026-11-19.md`

交接前额外修复评分入口：只按 PREREG 的 scene×policy 九组读取，避免把后来新增的 visual_guarded 复验混入正式评分。运行用的四份冻结源码未改变。

## 5. 正式九组数据与精确结果

正式输出根：

`C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\guarded_fallback_gui_20261119`

| 障碍 | 策略 | 结果 | 最小中心净空 m | 接触帧 |
|---|---|---|---:|---:|
| visible | stop | halt，未完成 | 4.5190 | 0 |
| visible | disable | reached，现有任务验收通过 | 3.4208 | 0 |
| visible | guarded | halt，未完成 | 24.9802 | 0 |
| unseen | stop | halt，未完成 | 24.9145 | 0 |
| unseen | disable | reached，但碰撞、验收失败 | 0.2501 | 374 |
| unseen | guarded | halt，未完成 | 24.9802 | 0 |
| late12 | stop | halt，障碍尚未激活 | 24.9145 | 0 |
| late12 | disable | reached，但碰撞、验收失败 | 0.2501 | 374 |
| late12 | guarded | halt，障碍尚未激活 | 24.9802 | 0 |

两组碰撞：L1 峰值 142.5619 N，L2 峰值 105.1797 N；首次接触帧 2233，末次 2628，实际接触 374 帧，累计 6.2333 s。首末跨度 396 帧含间断，不等于累计接触帧数。

三组 guarded 首次查询均为：22 个格，8 free、14 unknown、0 occupied；检查前向约 0.8833 m。每组 8 次主查询，0 clear。全部尚未接近障碍就停止，不能据此证明迟现障碍检测有效。

只有一个校园、seed=0、每格一次，没有统计成功率或跨场景泛化结论。中心净空不是表面间隙，也不是保守包络净空。

### 输出文件

- `REPORT.md`：结论、限制与待办。
- `score.json`：精确数值与历史地图核查结果。
- `PREREG.json`：协议与四份源码 SHA256。
- `progress.json`：active=null，9 组全部完成。
- `results.json`：退出码、运行时长及原始汇总。
- `source/`：本轮四份冻结运行源码。
- 各 `visible_* / unseen_* / late12_*`：config.json、process.json、stdout.log、stderr.log、summary.json、contact_probe.json、evidence.jsonl、flight.npy、最终 free/occupied 格。

## 6. 已完成的核验

- 假传感器运行 230 帧、净力 [3,4,0]：保存列表 200，但完整 records/frames=230，L1=7、L2=5，截断标记为真。
- guard 的 unknown / free / occupied 优先级已验证；相关文件 py_compile 通过。
- 正式九组全部 exit=0，接触传感器错误列表均空。
- 四份运行源码在整批前后 SHA256 一致，记录于 PREREG.json。
- 九组历史地图增量重建均等于最终地图。
- 三组共 24 次主 guarded 查询用当时地图复算，verdict 和各类计数零差异。

这里只复核新实验历史地图，没有追认旧稿的最终地图回放。

## 7. 排除的异常批次与当前窗口

### 排除数据

`C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\guarded_fallback_20261119`

这是最初 headless 尝试：预悬停通过，巡检中高度异常下降，第二组未完成即中止。已保留，不计入正式九组。GUI 重跑恢复基线，headless 差异根因仍未知，不要删掉或混入正式结果。

### 交接时窗口

另开一轮可视化复验，目录为正式输出下 `visual_guarded/`，**不属于九组主实验**。

- 启动参数 hold=900 秒；实际接手时可能已经自动关闭，需重新核实。
- 核查时 Isaac Sim PID=38924，面板 `Inspection STOPPED | halt`。
- 主控 PowerShell PID=8604，GPU.lock 当时内容 8604；进程退出 finally 会清锁。不要把该 PID 当永久有效。
- summary：guarded_halt，机体位置约 `(−0.000016,−0.000003,8.01536)`，supervision_active=true。
- 截图：`results/guarded_fallback_gui_20261119/visual_guarded/window.png`，已目视确认窗口正常、无人机可见、面板显示 halt。
- 本轮尚未收到用户对此复验窗口的新的人工确认；此前确认不能代替本次。
- 未修改无关训练任务。接手时重新列进程，不要按历史 PID 盲目 kill。

## 8. 复现与继续运行

在项目根 PowerShell：

```powershell
Set-Location -LiteralPath 'C:\Users\Administrator\Documents\ChatGPT\青苗计划'
& 'D:\Software\Miniconda3\envs\vla\python.exe' -u -X utf8 r3_collision_inject_20261115/score_guarded_experiments.py
```

评分脚本会重新生成正式目录的 score.json。保留原始数据。

**不要直接重新运行 run_guarded_experiments.py**：它的 OUT 固定且用 exist_ok=False，已存在会拒绝覆盖。新实验先复制脚本为新名字，通过 edit 工具设置全新 OUT/协议/schema，再启动。新批数据、源代码及配置必须独立保存。

单次可视化复验示例（`visual_guarded_next` 必须尚不存在；以下不是新一轮正式协议）：

```powershell
Get-ChildItem Env:WM_* | Remove-Item
$env:WM_BARRIER='1'
$env:WM_C_MIN='.40'
$env:WM_M_MIN='1'
$env:WM_Z_TOL='20'
$env:WM_GOAL_K='0'
$env:WM_COV_SCOPE='local'
$env:WM_STICKY='0'
$env:WM_STATIC='0'
$env:WM_SEED='0'
$env:WM_EVIDENCE='1'
$env:WM_FAILCLOSED='0'
$env:WM_GUARDED='1'
$env:WM_BARRIER_LATE_M='0'
& 'D:\Software\Miniconda3\envs\vla\python.exe' -u -X utf8 teleop_m1.py --inspection 'results/guarded_fallback_gui_20261119/visual_guarded_next' --playback-rate 8 --hold 900 --vehicle-shots 'results/guarded_fallback_gui_20261119/visual_guarded_next/vehicle_shots' --follower-asset 'assets/mounted_arl_so101_down_yaw_m90_candidate.usda' --campus-usd 'C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat\campus\lzu_yuzhong_v3.usd'
```

## 9. 接手任务：按顺序执行

### A. 首先诊断 14 个 unknown 格（当前最高优先）

1. 冻结本轮代码和正式结果，不在原目录重跑。
2. 用新输出目录复现第一条 guarded_query；保存对应原始深度、相机内外参/时间戳及 map_delta，而非只存最终地图。
3. 将每个查询格投影到相机，标明视场外、近裁剪、被自身遮挡、深度无效、体素化或射线 free 标记未覆盖。
4. 区分“确实没有自由空间证据”与“采样包络/量化不合理”。当前原因尚未确认，不得预写结论。
5. 若需观测动作，必须检查动作本身可达且有证据支持；不能先未经监督移动，再用后来的观测追认。

建议验收：未知格来源逐格可追溯；正常开阔场景能产生有效授权并完成任务；障碍条件持续保留监督；接触与任务完成分开计分。

### B. 再分离 scope / recertification 的贡献

只有回退具备可用性后，再冻结新版本做范围与检查时机对照。当前三组 guarded 太早停，因素仍被遮蔽，不能对它们的效果做因果归因。

### C. 第二套独立安全门盲注入

先写独立实现、可获得观测接口、隐藏故障标签和解盲规则。测审计的检出、误报、定位能力，避免作者知道实现后事后解释。当前尚未实施。

### D. 48 体素闭环消融与几何统一

在历史快照地图上干预，实际重新执行闭环，比较轨迹、接触、任务结果；不能只改变离线 verdict。独立报告中心距离、表面间隙、保守包络余量和误差来源。当前尚未实施。

## 10. 向用户汇报时的诚实边界

- 可以说：补了九组、修正了接触计数、历史地图可追溯、新回退保留监督但任务不可用。
- 不能说：受约束回退已经成功、理论得到验证、三因素因果证据已闭环、第二套门已验证或旧接触表根因已彻底找到。
- 不为写稿改门限；优先补工程与方法证据。
- CausalPhi 不是本轮低层控制器，不应为了创新叙事强行接入控制；本轮主线为可复核的安全门与回退实验。
- 用户要求交给另一个 agent；本次只制作交接，不自行创建新聊天、发送外部消息或结束无关任务。
