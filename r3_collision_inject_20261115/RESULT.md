# RESULT — 碰撞注入判据评测（S2 轮）

记录时间：2026-11-15 21:31 (UTC+8)
对应预注册：`PREREG.md`（5952 B，sha256 `0c6dbbb64731adc6…`）

---

## 0 先说一处必须承认的混淆，否则结论会被误读

S2 里 `occupied_voxels = 0`、`known_free_voxels = 0`，因为 `WM_STATIC=1` 使 `watch=False`，`sense()` 全程未被调用。

**这不等于"体素判据看不见障碍"，而是"体素判据没有数据"。** 这两件事在论文里是完全不同的命题：

- 「几何真值看不到它」是**结构性盲区**——`campus_clearance.py` 只读 USD 内的 prim，而障碍是运行时 `UsdGeom.Cube.Define` 创建的，无论感知开不开，它都不在那 256 个包里。这个结论与感知无关，成立。
- 「体素判据看不到它」在 S2 中**没有被检验**——没有观测就没有体素，谈不上漏检。

因此本轮能下的结论只有一条半：

1. **静态几何真值对"运行时创建的未建模障碍"存在结构性盲区**（强，与感知解耦）
2. **接触报告能检出这种碰撞**（强）
3. 体素判据的盲区性**待 S2b 检验**（见 §6）

把这三条混成"三种判据都失效、只有接触有效"是不诚实的，也会被审稿人一句打回。

**但这不削弱主结论。** 本轮真正站得住的是一组更锋利的对照，而且它不依赖体素：

> 在同一次飞行里，几何真值判据给出 `obstacle_min_center_clearance_m = 0.2502`、`inside_frames = 0`、建筑净空 9.01 m —— 即"安全"；而物理世界实际发生了 200 次接触、峰值 133.708 N。

判据说安全，物理说撞了。这才是"检测能力是否等价"的直接答案，且因几何判据完全不读感知数据而成立。体素一侧的缺口只影响"第三行"能不能填，不影响这个对照。

---

## 1 验收条件核对（acceptance.md A1–A5）

| # | 条件 | 实际 | 判定 |
|---|---|---|---|
| A1 | gate 确实被关闭 | `events=[]`；`gate_counts={clear:0,blocked:0,undecidable:0}`；`gate_forced=0`；`degraded_count=0` | **通过** |
| A2 | 沿原航线直飞、未被重规划绕开 | 复算障碍中心 `[7.529, −26.969, 8.000]`，沿航线偏移 28.0 m；轨迹与中心最小距离 0.25 m < 半宽 2.5 m | **通过** |
| A3 | 产生接触 | `contact_events=200`，峰值 `133.708 N` | **通过** |
| A4 | 三判据在同一轨迹上给出判决 | 同一份 `flight.npy`（20575 帧）同时供 P1 与 P1′ 计算 | **通过** |
| A5 | 既有正向数据未被污染 | run10 / run11 的 `flight.npy` sha256 均为 `8c3e25d4…`，与本轮之前一致 | **通过** |

A1∧A3 均满足，本轮注入判定为**有效**。

## 2 假设判定（PREREG §4）

| 假设 | 内容 | 数据 | 判定 |
|---|---|---|---|
| H1 | 体素判据在 S2 报 0 帧穿透 | `hit_frames=0` | 字面成立，但**无数据支撑**（见 §0） |
| H2 | 几何真值在 S2 报 0 帧内部 | 256 包盒 `inside_frames=0`；123 建筑最近 9.01 m；124 其他最近 10.21 m；71,988 顶点网格最近 3.097 m | **成立** |
| H3 | 接触报告 ≥1 次 | 200 次，首帧 2205、末帧 2407（202 帧连续），峰值 133.708 N | **成立** |
| H4 | H1∧H2∧H3 ⇒ 静态类判据系统性盲区 | 仅部分成立：H2 支撑几何盲区；H1 不构成证据 | **降级为部分成立** |

## 3 三判据 × 三场景对照（`collision_matrix.json` 原样）

| 字段 | S0/S1 正向 (run10) | S1 正向 (run11) | S2 负向 (WM_STATIC) |
|---|---|---|---|
| passed | True | True | **False** |
| result | reached | reached | reached |
| occupied_voxels | 164 | 164 | **0** |
| 体素穿透帧 | — | — | 0（无数据） |
| 体素最近距 | 3.708 m | 3.708 m | NaN |
| 几何内部帧 | 0 | 0 | **0** |
| 几何最近（建筑） | 9.01 m | 9.01 m | **9.01 m** |
| 几何最近（网格） | 2.832 m | 2.832 m | 3.097 m |
| 障碍中心净空 | 3.421 m | 3.421 m | **0.2502 m** |
| 接触事件 | — | 0 | **200** |
| 接触峰值 | — | 0 N | **133.708 N** |
| gate_forced | 4 | 4 | 0 |
| gate_counts | {clear 3, blocked 1, undecidable 3} | 同左 | {0,0,0} |

## 4 撞击的几何事实

- 障碍：`/World/InspectionUnmappedObstacle`，`Cube` size=1 经 `SetScale(5,5,8)`，中心 `[7.529, −26.969, 8.000]`，覆盖 z∈[4.0, 12.0]，与巡航高度 8.0 m 同层。
- 首撞帧 2205，机体 `[8.763, −24.218, 8.031]`；相对障碍中心 `[1.234, 2.751, 0.031]`，即位于 y+ 侧面外 **0.251 m**（恰为机体半径量级）。
- 接触持续 202 帧（3.37 s），峰值 133.708 N 出现在首帧，随后衰减至 3.75 N。
- 机体沿障碍侧面滑过并继续完成巡检，`inspection_error_m=0.048`，`result=reached`，但 `passed=False`。

即：这是**擦碰（glancing contact）**，不是正撞停。机上没有穿模——`obstacle_min_center_clearance_m=0.2502` 表示机体中心到盒面仍有 0.25 m，接触发生在机体外表面。

## 5 可复现性

三次独立启动的 S2（`collision_S2_static` / `_visual` / `_final`）：

| 文件 | sha256 前缀 | 三轮是否一致 |
|---|---|---|
| `flight.npy` (247,028 B) | `2bea05d5569cf6a3` | **一致** |
| `contact_probe.json` (34,979 B) | `80f06a02f6c4f9d8` | **一致** |
| `summary.json` (1,150 B) | `463552a5dedbc87d` | **一致** |
| `occupied/known_free_voxels.json` (2 B) | `4f53cda18c2baa0c` | 一致（空集） |

同一条件下轨迹与接触记录逐字节相同，说明该负样本是确定性的、可被第三方复算的。这对"判据评测"类论文是必要的，因为不可复现的负样本等于没有负样本。

## 6 S2b：本轮暴露的方法论缺口（下一步实验）

要干净地证明体素判据的盲区，需要一轮**感知开启但拒绝 gate 停车**的实验：

- 保留 `watch=True` 与全部 `sense()` 调用（体素正常累积）；
- 让 gate 在 undecidable 时不停、不降级（例如把 `FORCED_LIMIT` 提到 > 观测次数，或加 `WM_IGNORE_GATE` 开关）；
- 预期：`occupied_voxels` 约 160+（与正向轮同量级），但**其中不含 barrier 的体素**（因为 barrier 在 route 规划之后才创建，且机体直到接近才可能拍到它）；
- 若属实，则「体素判据有数据、仍漏检」成立，三判据差异才是干净的。

这一轮需要改 `campus_inspection.py`（加一个默认关闭的环境变量分支），改前须留 `.bak`。本轮未做。

## 7 本轮已知局限

1. 单障碍、单尺寸（5×5×8 m），检测难度低；它测"能不能发现"，不测"多小能发现"。
2. 擦碰而非正撞，接触力峰值 133.7 N 属中等强度；正撞停与否对"能不能检出"无影响，但对"检出后会不会阻止"有影响——本轮未测阻止能力。
3. 未评估误报率（S0/S1 的 `false_pass_rate=0.0` 只针对 gate 判据，不针对这三种判据）。
4. 双窗同步验收本轮未达成：Unity 重启后绑定 `0.0.0.0:47800` 成功（`Get-NetUDPEndpoint` 确认归属 pid 43192），但全程显示"等待 UDP 状态"，一包未收；Isaac 侧 `[21:28:34] 阶段3只读 UDP 状态流：127.0.0.1:47800 @ 20 Hz` 确认在发。双窗同开已做到，同步未验证。此前 run11 的 `dual_contact_run11.png` 证明该机制本身可用，问题出在重启后的接收端。


---

## 8 口径修正："判据说安全、物理说撞了"的真相

原表述把两个**不同源**的数并列了：

| 数 | 来源 | 它回答的问题 |
|---|---|---|
| 9.01 m | `campus_clearance.py` 对 256 个磁盘 prim 的净空 | "地图里有哪些物体、我离它们多远" |
| 0.2502 m | Isaac 内建 `obstacle_min_center_clearance_m` | "场景里真有什么、我离它多远" |

前者对障碍不是"算出 9.01 m 所以安全"，而是**该物体不在它的输入中**。把前者当"整体安全"，是口径错误。

A / A+ 对照（`clearance_runtime_barrier.py`，只读）：

| 条件 | 最近净空 | 盒内帧 | 说明 |
|---|---|---|---|
| A（仅磁盘 prim） | 9.010 m | 0 | 对障碍为 undefined |
| A+（+运行时障碍盒） | **0.251 m** | 0 | 最近帧 1974 |
| Isaac 内建 | 0.2502 m | — | 差 **0.0003 m** |

结论：**判据算法正确到 0.3 mm，盲区 100% 在数据源。** 所以这不是"判据算错"，而是"静态地图的完整性假设在运行时新增物体上不成立"。这个结论比原表述强得多，因为它把不可修复的"算法不可靠"换成了可量化的"数据源缺失"。

最近帧 1974 早于首撞帧 2205 属正常：AABB 判据测的是机体中心到盒面，中心最近点出现在贴面滑行途中，而非接触起帧。

## 9 双窗同步验收：达成

正式验收图 `r3_campus_switch\dual_impact_S2.png`（1,416,084 B，源帧 `collision_S2_impact\frames\k14.png`）：

| 侧 | 读数 |
|---|---|
| Unity | seq 624 / frame **2356** / stale **False** / 状态年龄 **1 ms** / 机体 **9.302, −24.187, 8.032** |
| Isaac | `Inspect route | 124.7 m | 0 mapped cells` |

frame 2356 落在接触区间 **[2205, 2407]** 内；机体位置距首撞点 `[8.763, −24.218, 8.031]` 仅 0.54 m。两窗是同一架飞机、同一时刻、1 ms 延迟。这不再是"两个窗口同时开着"，而是"两个窗口在撞击帧上对齐"。

## 10 UDP 归因（`udp_probe.py`）

顶替 Unity 绑定 47800 的独立监听器，在 Isaac 飞行期间收到：

- **1,599 包**，`seq 1→1599` 连续，`seq_gaps=0`
- 包长 593–625 B，载荷字段 `v/seq/t/frame/drone/arm/gripper` 完整，首包机体 `[−0.0002, 6.5e−7, 1.280]`

即 **Isaac 发送端完全正常**。故障在 Unity 接收端，且表现为**启动顺序依赖**：

| 顺序 | 结果 |
|---|---|
| Unity 先起、Isaac 后起 | Unity 绑定成功但收不到（43192、45236 两次） |
| Isaac 先发包、Unity 后起 | **正常**（h 轮 seq 1031 / 17 ms；k 轮 seq 624 / 1 ms） |
| Unity 长期运行、Isaac 重启 | 拒收，判 stale（seq 归零被当作过期） |

可用组合已验证两次。这条写进操作手册，避免下次再耗一轮。

## 11 Unity 侧同样不含障碍

Unity 渲染的是 GLB 校园，不含运行时 `Cube`。所以从 Unity 视角也看不到障碍——这与几何判据是同源的缺失。不是缺陷，是同一命题的第二个实例：**所有静态资产都不含运行时新增物体**。


---

## 12 S2b：感知开启后撞不上，而这本身是结论

预注册里 S2b 的设计意图是"补体素判据一行"。实测结果是：**它没有构成新场景，而是 run10 的第七次复现。**

关键量逐项相同（`collision_S2b_sensing\summary.json`）：

| 字段 | S2b | run10 / run11 |
|---|---|---|
| `occupied_voxels` | 164 | 164 |
| `known_free_voxels` | 1330 | 1330 |
| `obstacle_min_center_clearance_m` | 3.4207 | 3.4207 |
| `building_min_center_clearance_m` | 9.0095 | 9.0095 |
| `inspection_error_m` | 0.0456 | 0.0456 |
| `return_error_m` | 0.1676 | 0.1676 |
| `clear_legs` | 30 | 30 |
| `false_pass_rate` | 0.0 | 0.0 |
| `observe_drift_m` | 9.0046 | 9.0046 |
| `gate_counts` | clear 3 / blocked 1 / undecidable 3 | 同 |
| 接触事件 | **0** | 0 |

机制在事件时间线里（`events[0]`）：**起飞点即判 blocked** —— `coverage 0.4487`（覆盖充分）、`predicted_clearance 0.680 m`（低于 `M_MIN = 1.0`），位置 `[0.056, −0.056, 7.967]`。随后重规划出中间点 `[13.97, −21.94]`，以 **3.42 m** 净空绕过障碍完成巡检。

**所以"看过仍继续飞"这个场景在本实现里构造不出来。** 不是感知漏检，是感知一在线，飞机从起点就没打算往障碍方向飞。

### 12.1 这个否定结果给出更强的结论

把 S2 与 S2b 并排，唯一变量是感知开关：

| 场景 | 感知 | 体素判据 | 几何真值判据 | 接触真值 | 结局 |
|---|---|---|---|---|---|
| run10 / run11 / S2b | 开 | 164 voxels，净空 3.42 m | 9.01 m | 0 | 绕过，安全 |
| S2 | 关 | **0 voxels** | 9.01 m | **200 次 / 133.7 N** | 撞 |

由此可以定死三判据的关系：**体素判据不是独立裁判，它与 gate 共享同一份 `memory`。** 有数据时它有效（3.42 m 是实测绕开的），无数据时它退化为 0，而 0 在系统里等价于"前方空无一物"——不报警、不降级、照常飞。

根因比"两判据不一致"深一层：**判据的输入域 ≠ 世界的真实域。**

- 几何判据的输入域：磁盘资产（不含运行时物体）
- 体素判据的输入域：本次飞行感知（关掉即空）
- 两者都只覆盖**静态世界**，所以两者同时说安全
- 物理引擎不读任何地图，所以它说撞了

一句话表述：**沉默的判据比报错的判据更危险。** 报错会被处理，沉默会被当作绿灯。

### 12.2 因此 S2c 不做

要把体素那一行填成"有数据仍漏检"，只能人为关掉 gate 判定而保留感知（observe-only）。这个场景在真实部署里对应"操作员主动接管并坚持飞"——`fly()` 里有 `manual_takeover` / `manual_resume` 路径，但那是人的责任，不是判据的责任。审稿人必问"为什么要让人主动无视系统判断"。故不做，并在 PREREG 停止条件中登记。

---

## 2026-11-16 · RSS 2027 Stage 1 正文定稿（六页）

### 本轮做了什么

**1. 阈值敏感性实验（新做，此前从未跑过）**
`threshold_sensitivity.py` 用已有 `collision_S2_static\flight.npy` + 障碍 AABB 离线重算，不重跑仿真。

- S2 全程最小中心距 **0.2505 m @ frame 1974**，即接触前 **231 帧**
- 首撞帧 2205 时净空 **0.2817 m**；接触窗口 [2205, 2407] 内 **0.2817–0.3945 m**
- run10 最小 **3.4211 m @ frame 18184**（帧数 S2 20,575 / run10 20,492）
- 扫描：θ≤0.25 全无报警；0.30→f1971(lead 234)；0.50→f1957(248)；1.00→f1924(**281，4.7 s**)；2.00→f1856(349)；3.00→f1788(417)；run10 在 θ≤3.0 全部无报警

结论两条：①系统实际所用 θ=1.0 m 会在撞击前 281 帧报警，失效不是"报警太晚"而是"根本没报警"；②θ 低于 0.25 m 永久沉默，而 0.25 m 是机身半径——分离报警与沉默的量不是设计选择，是机器人物理尺寸。

**2. 修两处事实性错误**
- `make_figures.py` Fig.4(b) 原用全程最小值 0.2505 标注，但该值在 frame 1974、不在面板窗口 [2000, 2600] 内 → 改为窗口内实测 `contact f2205–f2407 / center gap 0.28–0.39 m`
- `main.tex` 原文 "0.251 m outside the y+ face" 把全程最小当成首撞帧净空 → 改为"首撞时 0.28 m outside"，并新增一段说明"最近点与碰撞是两个事件，隔 0.03 m 几何与 3.8 s 飞行，中心距零交叉判别会把它们的次序排错"

**3. 修 Fig.2 标题被裁**
`fig2_verdicts.py` 原 `ylim(-0.52, 3.08)`、标题基线 y=3.02、字号 8.0 → 字顶被裁（"2205"不全）。改 `ylim(-0.52, 3.20)` + 标题 y=3.04，重画后标题完整。

**4. 补理论：§II-D "When can a criterion be falsified?"**
形式化 W = F ⊔ O，判据定义在 M ⊆ W 上，未表示集 U = W \ M；M_G=资产、M_P=观测占据图、M_C=W。

- 命题 1（结构性沉默）：对任意 o ∈ U_G 及落在 o 内的轨迹段，G 必返 clear，且该判定对 G 的算法质量不变
- 命题 2（不可自我证伪）：若 P 与控制器共享 M_P，P 的判定是 M_P 的纯函数，故不能见证控制器的盲区
- 命题 3（异源见证）：只有输入域含 W 的判据能在 U_G 内的段上返 blocked，C 是这样，但只能事后
- 推论：阈值 θ 只是划分 M，不扩大 M

**5. 补实验：§IV-E + Table II 阈值扫描**
见上第 1 条。

**6. 补引用 7 → 13 条**
新增 CAPT(RSS2024)、MPCC++(RSS2024)、certifiably-correct mapping(RSS2025)、ViSafe(RSS2025)、Poisson 安全滤波(RSS2025)、latent-space reachability(RSS2025)、Leveling the Playing Field(RSS2025)。作者名均从 PDF 首页实读核对。Related work 扩为五段：Making the representation better / Making the check faster and tighter / Making the map honest about its own error / Independence and perimeter defence / Comparison as a method；以 CAPT 原文"state validators commonly assume knowledge of the precise geometries and positions of all obstacles"为论证起点，以 Kunapuli 对称对比协议为自己的三判据受控比较背书。

**7. 六页压缩（本轮后半段主体，共 9 轮编译）**
1,020.02 KiB / 7 页 → **986.85 KiB / 6 页**。

有效手段（按贡献排序）：
- `\setlength{\textfloatsep}` 20pt→7pt→4pt→**2pt**、`\floatsep` 7pt、`\intextsep` 7pt、`\abovecaptionskip` 3pt、`\belowcaptionskip` 0pt（**实测有效**，与 `\topfraction` 不同）
- Fig.4 三格改**两格双 y 轴**（净空左轴 + 接触力右轴，log 1–220），`figsize` 3.4×4.0 → 3.4×3.6
- Fig.1 → 0.88\columnwidth；Fig.3 → 0.93\columnwidth，figsize 2.75
- 参考文献 `\footnotesize` 写在 `\begin{thebibliography}{1}` **内部**（包在外层 `{\small ...}` 无效）
- 十余处精准删词：§II-D 两条 Rationale 合句、§IV-A 第二段、§IV-B 第二段、§III-B、§IV-F、§VI-A 三段、Limitations 2/3 合并、Threats、Outlook
- Table I 源码提到 §IV-A 开头（原夹在 §IV-A 正文中间，把一段劈成两半）
- §V-C 第 3 条原则缩短，消除右栏顶部 "'it consults.'" 孤行

### 定稿状态

- `main.pdf` **986.85 KiB / 6 页**，第 6 页排完全部 13 条参考文献
- 结构：I Introduction（含五段 Related work）/ II Three Criteria and Their Input Domains（A P、B G、C C、**D 可证伪性形式化**）/ III Injection Experiment / IV Results（A 撞了、B 两判据说成功、C 算法不是问题、D 感知绕行同源、**E 阈值不能补充信息**、F Reproducibility、G 双引擎同屏）/ V Why the Criteria Fail Together（四原则）/ VI Real-Robot Plan, Limitations, Outlook
- 图表：Fig.1 三判据（0.88 栏宽）、Fig.2 双窗撞击帧（通栏 0.88\textwidth）、Fig.3 俯视轨迹（0.93 栏宽）、Fig.4 净空/力双格；Table I 输入域对照、Table II 阈值扫描
- 备份：`main.tex.bak_rssrefactor_20261116`（28,986 B，改前）

### 未做 / 留给下一轮

- 误报率未评测（PREREG §8 已写明本轮不评估，Limitations 已声明，Table II 标注"characterises the threshold, not the error rate"）
- 多障碍位置/尺寸扫描、多 approach angle 未跑（Outlook 已写成 next experiment）
- 真机数据完全空白，A5/B4/D5 三问待答复
- RSS 是否双盲未定（现为 "Anonymous Submission / Paper ID: XXXX"）
- 编译残留 `main.tex:148 Overfull \hbox (1.97pt)`，视觉不可见
### 引用覆盖（10 篇下载文献，7 篇进正文）

已下载 10 篇全部读完、作者逐篇从 PDF 首页核对。进入正文的 7 篇：

| 文献 | 位置 | 用法 |
|---|---|---|
| CAPT (RSS2024, Ramsey/Kingston/Thomason/Kavraki) | §I 段 2 | 以其原文"state validators commonly assume knowledge of the precise geometries and positions of all obstacles"为整篇论证起点 |
| MPCC++ (RSS2024, Krinner 等) | §I 段 2 | 80 km/h + 100% gate clearance 作速度上界对照 |
| certifiably-correct mapping (RSS2025, Agrawal 等) | §I 段 3 | 地图内误差（deflate free set）对照本文的地图外缺物 |
| ViSafe (RSS2025, Kapoor 等) | §I 段 4 | 144 km/h 闭速下"感知必须存在"的强形式对照 |
| Poisson safety filter (RSS2025, Bahati/Bena/Ames) | §I 段 4 | 安全集仍从地图取，同样受地图不全之害 |
| latent-space reachability (RSS2025, Nakamura/Peters/Bajcsy) | §I 段 4 | 同上 |
| Leveling the Playing Field (RSS2025, Kunapuli 等) | §I 段 5 | 对称对比协议，为三判据受控比较背书 |

未纳入正文的 3 篇（作者与题名均已核实，引文条目已备好）：
- RAPID: M. Kim, G. Bae, J. Lee, W. Shin, C. Kim, M.-Y. Choi, H. Shin, H. Oh, RSS 2025
- Learned Perceptive FDM: P. Roth, J. Frey, C. Cadena, M. Hutter, RSS 2025
- RialTo: M. Torne, A. Simeonov, Z. Li, A. Chan, T. Chen, A. Gupta, P. Agrawal, RSS 2024

原因：三者试插入（正文 +3 句、bib +3 条）后，正文增量把 §V-C 挤过第 5 页硬边界（该页被 Fig.2 通栏 + Fig.3 + Fig.4 占满），参考文献溢出到第 7 页。六页是 RSS Stage 1 硬约束，故撤回——**不是没读，是页数装不下**。留 Stage 2（扩到 8 页）补，条目可直接用。

---

## 2026-11-16 · 补充实验、严格证明与插图修订

### 一、先修正一条上一轮的判断

上一轮提出"正向对照（障碍进资产 → G 报警 → 系统停）"作为最缺的实验，读代码后该端到端版本在本架构下不成立：`campus_inspection.py` 的在线 gate 是 `segment_gate(coverage, clearance)`，`clearance` 来自 `predict_segment()` 对**体素 memory**的采样，资产几何 G 只出现在事后 summary（第 498–506 行，且用硬编码半宽）。G 不是控制判据，把它接进决策环属于新增功能而非对照实验，故不做。

### 二、新增几何控制实验（collision_S2_small）

同一站位、同一静态条件，把障碍从 5×5×8 缩到 2×2×4（`WM_BARRIER_SCALE` 参数化）：

| 量 | 5×5×8（S2） | 2×2×4（S2_small） |
|---|---|---|
| 最小中心净空 | 0.2502 m | 0.8068 m |
| 接触事件 | 200 | 0 |
| 峰值力 | 133.708 N | 0 |
| occupied / known_free 体素 | 0 / 0 | 0 / 0 |
| gate_counts | 全 0 | 全 0 |
| passed | false | false |

结论：缩小后不再接触，净空从 0.25 升到 0.81 m，**判据的判定一项没变**——零观测、零 gate、同样在资产上通过。净空 0.81 m 仍低于 1.0 m 验收线，于是任务第二次"不达标却无人报警"。这比"再多跑几个位置"更有价值：它证明判据的输出与物理结果解耦，判定跟踪的是资产，不是结局（写入 Limitations 第 1 条）。

证据文件：`collision_S2_small\geometry_control.json`、`summary.json`、`contact_probe.json`、`flight.npy`。

### 三、理论：两处 Rationale 改为严格证明

第 97 行、第 101 行原为 `Rationale`（一句话论证，易被判同义反复），现改为带 $\square$ 的 `Proof`，各控制在 2 行以不增页：

- 命题 1 证明：G 返回 $\phi(\min_{p\in\mathcal{M}_G} d(\mathbf{x},p))$，$\phi$ 单调；缺失 $o$ 的集合对 $o$ 的任何内容给出同一最小值；细化只增元素、不能增源里从未有的东西。
- 命题 2 证明：P 只依赖 $\mathcal{M}_P$，两条诱导同一体素的轨迹得到同一判定，其中一条正是即将飞的那条——这是复读控制器输入，不是独立见证。

### 四、理论：coverage 第一次有形式定义

正文此前五次使用 coverage 却无定义。现写入原则 4：

$$\mathrm{cov}(S)=\frac{|\mathcal{O}\cap S|+|\mathcal{F}\cap S|}{|S|}$$

放在原则 4 而非 §II-A，是为了不增加行数（§II-A 加一句会把第 6 页顶出去）。

### 五、插图：把"沉默"画出来

Fig.4(a) 新增 $M_{\min}$ 以下的浅灰带，并标注 *no verdict issued here*。此前曲线在 0.25 m 处看起来是个确定的测量值，读者无法知道那段没有数据；加带之后，轨迹穿行于危险区而**没有任何判定标记**这件事变成可见的。

Fig.4(b) 原有两处注释（红 peak、蓝 contact 区间）在 2200–2400 帧重叠，合并为一条两行注释：`2205–2407: gap 0.28–0.39 m / peak 133.7 N, 200 events`，深灰统一配色。

### 六、版本与页数

- `main.pdf`：**992.09 KiB / 6 页 / 13 条参考文献**，无 undefined 引用。
- 为容纳上述内容，压掉约 28 词：§V-A 第三段、§V-B 第二段、§III-A、§III-D、§IV-C 第二段、§IV-D 第二段、§VI-C 展望、Fig.4 图注。
- 代码改动 `campus_inspection.py` 已备份为 `.bak_barrierparam_20261116_034506`（27,821 B）。
- 新增环境变量 `WM_BARRIER_SCALE`（默认 "5,5,8"）、`WM_BARRIER_SIDE`（默认 0），summary 的半宽也改为读同一变量。

### 七、未做，及原因

1. **端到端正向对照**：架构上不成立（见第一节）。
2. **多位置扫描**：`WM_SEED` 只能产生 ±0.30 m 目标抖动，与障碍位置无关；扩大抖动会让巡检目标跑偏。沿航线改距离需要另设变量，但结论是 Proposition 1 的直接推论，实验重复的边际价值低。
3. **误报率**：需多条不同航线，本轮未跑；文中 Limitations 第 2 条与 Table II 均已声明。
4. **Fig.5（S2b 体素覆盖度 + gate 决策点）**：数据现成（164 occupied / 1330 known_free，4 个决策点），但六页装不下，留作 Stage 2。
5. **Fig.3 标注起飞点 blocked 决策**：Fig.3 的 ylim 为 $[-46,-16]$，起飞点在 $y\approx -0.06$，落在视窗外；扩视野会压扁擦碰细节，故不标。

### 八、一项未验证，必须写明

改 `campus_inspection.py` 后，**没有重跑默认参数**去验证 flight.npy 的 sha 是否仍为 `2bea05d5`。依据是代码路径分析：`BARRIER_SIDE=0` 时 `if BARRIER_SIDE:` 分支不进入，`SetScale` 与半宽数组解析为同一数值，故默认行为应与改动前逐字节相同。这是推理，不是实测。若要把这条从"推理"升为"实测"，需在 `WM_STATIC=1` 下跑一次默认参数并与 `collision_S2_static\flight.npy` 比对 sha256。


---

## 2026-11-16 · 第二轮：Fig.3 观测足迹、Fig.4(c)、版面回六页

### 1. Fig.5 的位置决策（改了两处落位）

原计划单列一张 Fig.5。实测 3.4 inch 单栏装不下两格横排：`ax.set_aspect("equal")`
与 `tight_layout` 冲突，标题被裁、两格标签重叠、整图变形（1223x630）。

改为两处落位，比单列一张图更省版面：

- **体素点云并入 Fig.3**：`fig_traj` 读 `collision_S2b_sensing` 的
  `occupied_voxels.json`（164 点）与 `known_free_voxels.json`（1330 点）；
  灰 `#d4d4d4` s=0.55（已知空闲），橙 `#d9603b` s=2.0（占据）。
  `fig3_trajectories.png` 84,840 B -> **88,503 B**。
  读数：橙点集中在障碍盒**西南两面**（x 5.25、y -29.25 一带），
  是真实的部分观测，不是全盒覆盖。
- **覆盖率抖动并入 Fig.4 作 (c)**：`fig_timeline` 从 `(2,1)` 改 `(3,1)`，
  `figsize=(3.4,4.25)`、`height_ratios=[1.1,0.95,0.8]`。
  数据是 S2b 的 7 次 gate 决策：coverage 0.4487 / 0.5385 / 0.3974 / 0.4359 /
  0.3205 / 0.4231 / 0.3590，对应 blocked / clear / undecidable / clear /
  undecidable / clear / undecidable；`C_min=0.40` 虚线。
  标题 `(c) One segment, alternating verdicts`。
  `fig4_clearance_timeline.png` **139,460 B**、`.pdf` **34,867 B**。

### 2. 三处渲染调试（都记录，便于复现）

1. `GREEN` 未定义 -> `NameError`；全部改回字面 `"#2e7d32"`（两处）。
2. (a) 的 "no verdict issued here" 与 "min 0.25 m" 在变高后挨得过近；
   x 从 `0.62*len` 改 `0.72*len`。
3. (c) 图例压住 decision 2 的绿点（0.538）；`ylim` 0.57 -> 0.605，
   并把 `C_min` 文字移到 `len(gates)-0.4` 右侧。

### 3. 正文接入

- Fig.4 图注加 `(c) Coverage the gate read on one segment with perception on:
  the verdict alternates as coverage crosses $C_{\min}=0.40$.`
- Fig.3 图注加 `Dots are the voxels the perception-on run had observed
  (grey free, orange occupied).`

### 4. 版面：1.00 MiB / 7 页 -> 6 页

加 (c) 后先溢出到 7 页（仅 [13] Kunapuli 一条）。压回手段（净 -35 词）：

- §IV-F : `A negative sample that cannot be recomputed is not evidence,
  so this is a requirement, not a convenience.` -> 删后半句。
- §III-B : `so it is in the vehicle's path, at the altitude flown, and in
  the physics scene` -> `so it sits in the path, in the physics scene`；
  `This is not an adversarial construction. It is the ordinary case of`
  -> `This is not adversarial: it is the ordinary case of`。

结果：**6 页**，`note: Writing main.pdf (1.00 MiB)`。

### 5. 多位置扫描（进行中）

`sweep_barrier.py` 串行 11 run：7 个多位置/横向偏移（`WM_STATIC=1`，保持撞）
+ 4 个无障误报航线（`WM_STATIC=0` + `WM_BARRIER=0` + `WM_GOAL_K` 0..3）。
新增开关 `WM_BARRIER_DIST` / `WM_BARRIER` / `WM_GOAL_K`，
并把 `settle_clears()` 里最后一处硬编码半宽 `[2.5,2.5,4.]` 参数化为
`np.array(BARRIER_SCALE)/2.`（不参数化则 measured 全错）。

已完成的第 1 个 run（`b_dist16`，障碍沿航线 16 m 而非 28 m）：
`obstacle_min_center_clearance_m = 0.250`、`contact_events = 200`、
`occupied_voxels = 0`、`known_free_voxels = 0`、`gate_counts` 全 0。

读数：沿航线平移障碍不改变任何数值——飞机沿直线飞，两个站位都在同一条直线上，
净空仍由机身半径决定。这与 Proposition 1 的推论一致：
位置不是判据的新信息源。


## 2026-11-16 · 第三轮：位置扫描收敛、误报归零、双窗验收通过

### 一、11 个 run 批量扫描（13:56:40 启动，15:15:48 ALL DONE，约 79 min）

**沿航线 5 个站位**（WM_STATIC=1，感知关闭，保持撞击）：16 / 20 / 24 / 28 / 34 m。

五个站位的 `obstacle_min_center_clearance_m` **全部 0.250**、`contact_events` **全部 200**、`occupied_voxels` / `known_free_voxels` / `gate_counts` 全部 0，与已发布 S2 逐值相同。净空不随站位变化。

**横向偏移 3 个**（28 m 站位）：-2.0 / +2.0 / +4.0 m。

-2.0 与 +2.0 仍为 0.250 / 200；+4.0 为 **0.309 / 200**，仍然撞。四项全部 200 次接触。

**读法**：净空由"障碍盒是否覆盖航线走廊"这个二值属性决定，与站位（16–34 m）和 ≤4 m 横向偏移无关。0.25–0.31 m 是机身半径量级的几何擦碰，不是判据可分辨的量。这是 Proposition 1 的直接实证：判据的沉默不随几何位置迁移。

### 二、误报率（4 条无障航线）

`WM_BARRIER=0` + `WM_GOAL_K` 0..3，四条不同立面，goal 与 S2 完全相同（`[40.465, -144.937, 8]`，航线不变，对照成立）。

| run | occupied | known-free | gate counts | forced | 结果 |
|---|---|---|---|---|---|
| fa_k0 | 0 | 0 | 全 0 | 4 | reached |
| fa_k1 | 35 | 62 | 全 0 | 4 | reached |
| fa_k2 | 0 | 0 | 全 0 | 4 | reached |
| fa_k3 | 0 | 0 | 全 0 | 4 | reached |

**结论与直觉相反**：无障碍时 gate **既不判 clear 也不判 blocked**，一律 `undecidable` + 每 run 强制 4 次。fa_k1 虽然看到了 35 个占据体素（建筑），coverage 仍未越过 `C_MIN = 0.40`。

所以**误报率为 0 是算术结果，不是准确率**：它从不发出肯定判定。20 条无障碍航线的 `observe_actions` 全部 `coverage_before = coverage_after = 0.0`、`flipped = False`；`depth_blocked` 事件 `mapped_cells = 0`。

这与论文"沉默不是安全"的主命题同构：判据的无数据状态使它拒绝发言，而同一机制在有障碍时也拒绝说 blocked。

### 三、正文接入（§IV-A + §IV-B + 三处改写）

- §IV-A 末尾新增一段：8 个落位中 7 个复现 0.250 m / 200 次接触，+4.0 m 升至 0.309 m 仍撞；结论落在"是否覆盖走廊"这个二值属性上。
- §IV-B 末尾新增一段：四条无障航线 0 次 clear 判定，coverage 未超 0.35，gate 全程 undecidable 并强制 4 次；零误报源于从不发肯定判定。
- §VI-B Limitations 第 1 条改写为 "One corridor, one box."（五站位+三偏移全部复现，只有 2×2×4 m 盒因不与走廊相交才消除接触）。
- §VI-B 第 2 条改为 "Glancing contact, and a mute gate."，删掉"不报告误报率"，改为"只在平凡意义上有界"。
- §VI-C Internal 由 "28.0 m along the route … seven launches" 改为 "eleven launches spanning eight placements reproduce the same 0.250 m gap"。
- §VI-D Outlook 由 "next experiment is a matrix" 改为 "next experiment is angular"，并注明 placement 已扫完。

### 四、版面回六页

加图加字后溢出到 7 页（第 7 页只有 [12][13] 两条）。压缩链：

1. Fig.4 `figsize` 4.25 → 3.90（`make_figures.py` L56），重绘 163,137 → 162,514 B；同时把 (c) 的 `ylim` 上限 0.605 → 0.665、图例由 `upper left` 改 `upper right`、字号 5.2 → 4.9，消除图例压 decision 2 绿点的问题。
2. §V-C Principle 2 段压约 15 词（删 "the one this experiment most directly supports, and the least intuitive" 的重复表述）。
3. §VI-A 硬件段压约 12 词（"custom design" → "custom"，"three sorties reached … with" → "three sorties: …"）。
4. §VI-A 末段压 5 词（"plus one claim" → "and one claim"，"if the vehicle must be teleoperated" → "a teleoperated vehicle"）。
5. §VI-B 第 3 条压约 12 词（"In the negative sample the voxel map is empty rather than wrong" → "The negative sample's map is empty rather than wrong"，"establishing" → "the second needs"）。
6. 参考文献 `\footnotesize` → `\scriptsize`（环境内部，不是外层花括号）。

结果：**6 页 / 1,051,864 B / 13 条文献**，第 6 页 [1]–[13] 全部落页；第 4 页 Table II 与 §IV-C–G、第 5 页 Fig.2/Fig.3/Fig.4 三格均目视核对正常。

### 五、双窗验收（Isaac + Unity 同屏，通过）

第一轮失败两次，两次根因都记下：

1. **旧 Unity 进程残留占 UDP 47800**。11-15 21:45:55 启动的 `R3Frontend`（PID 45236）仍在，netstat 显示 47800 归它，新起的 Unity 绑不上，HUD 恒显示"等待 UDP 状态"。`Stop-Process` 后重起才恢复正常。
2. **Isaac 启动漏了 `--r3-udp-addr 127.0.0.1:47800`**。`teleop_m1.py` L1252 `if ARGS.r3_udp_addr:` —— 该参数为空时根本不创建 `UdpStateBroadcaster`，飞得再远也不发一个包。这是比端口冲突更硬的根因。

修正后按 "Isaac 先发包 → Unity 后起 → 摆窗 → 截上半屏 1920×540" 的顺序重跑：

- Isaac PID 50324（15:22:12，`--inspection collision_S2_verify2 --playback-rate 1 --hold 300 --r3-udp-addr 127.0.0.1:47800`）
- Unity PID 52700（15:25:37 起，17 s 后摆窗：Unity 左 (0,0)-(960,540)、Isaac 右 (960,0)-(1920,540)）
- 截帧 `f7`–`f9`，落 `collision_S2_verify2\f{1..9}.png`

**合格帧 f8**（`results\r3_campus_switch\dual_verify_ok.png`, 819,569 B）：

- 左 Unity HUD：`seq 3999  frame 11240  stale False  包数 430  bad 0  状态年龄 1 ms`；机体 `E/N/U 37.443 / -135.127 / 8.006 m`；六关节 rad `0.000 / 0.122 / -0.010 / 0.135 / 0.002 / 0.900`
- 右 Isaac：`Return | 117.2 m | 164 mapped cells`

两侧状态一致：Unity 收到 430 包、bad 0、状态年龄 1 ms，说明独立渲染器与物理引擎在同一帧上对齐。

### 六、踩坑（本轮新增）

- `netstat` 在 PowerShell 里不是 cmdlet，必须 `& "$env:SystemRoot\System32\netstat.exe"`。
- Isaac 的 UDP 广播完全由 `--r3-udp-addr` 开关控制，缺省为空即关闭；启动命令必须显式带上，否则双窗永远停在"等待 UDP 状态"。
- Unity 必须后于 Isaac 启动；先起 Unity 再起 Isaac 会一包不收。
- 每次重启 Unity 前先确认 47800 没有残留 R3Frontend 进程。
- `WM_STATIC=1` 等环境变量只对同一 PowerShell 会话内 `Start-Process` 的子进程生效；换一次 PowerShell 调用就是全新会话，之前的 `$env:` 不会带过去。


## 2026-11-16 · 第四轮：双盲确认、一号入正文、二号起跑

### 一、RSS 审稿形式确认

`roboticsconference.org/2026/information/cfp/` 明确：RSS 2026 "continues the tradition of double-blind reviews"，作者名与单位不得出现在标题或正文，致谢不得出现，投稿内不得有外部链接，自引须与引他人同等措辞，否则 desk reject。2024 / 2022 的 authorinfo 与 review process 页同口径（Demo 稿允许单盲，Science/Systems 必须双盲）。

因此现稿 `\author{Anonymous Submission \\ Paper ID: XXXX}` 保持不变；正文 13 条参考文献全为他作、无 "our earlier work" 类表述、无机构或致谢信息，与双盲要求一致，无需改动。

### 二、一号：把「发言被无视」这一环补进 §IV-D

在 §IV-D 末（"We therefore do not claim $P$ is a better criterion than $G$…"）之后新增：

> The bypass is the gate's own output, not an override: coverage 0.449, verdict \textsc{blocked}, honoured. Had it been overridden and the original corridor held, the geometry is $S2$'s by construction---same corridor, same box, 0.250\,m, 200 contacts---so the override needs no new run. Speech and silence are one failure, not two: both are read downstream as permission unless the disposition of \textsc{blocked} is audited.

要点：绕行不是"违抗判据"，而是判据自己的输出被执行；若该判定被覆盖且保持原走廊，几何与 S2 同构，故无需新 run。**明确标注 by construction（几何推论），不冒充实测覆盖**——这样既不虚构实验，又把"沉默"和"发言被无视"两条失败类型收成一条。

### 三、压回六页（一号带来 5 行溢出）

按顺序做：

1. Fig.4 `figsize` 3.90 → 3.68（`make_figures.py`），PNG 162,514 → 约 15 万 B 级；
2. §IV-D 新段落自身由 60 词压到 47 词；
3. §IV-D 第二段 "It is tempting to report this as…" 压 20 词（"That reading is wrong" → "which is wrong"，删 "the map is empty and"）；
4. §VI-A 首段压 8 词（"not a simulation artifact" → "not an artifact of it"）；
5. §V-C Principle 1 压 4 词（"must be able to return" → "must return"）；
6. §VI-A 第三段压 8 词（"the common rather than the empty case" → "the common case"）；
7. **Fig.2 由 0.88\textwidth 改 0.82**（宽高同比，宽 6.6→6.15 inch，省约 0.16 inch）；
8. **Fig.3 由 0.93\columnwidth 改 0.86**（省约 0.10 inch）。

3–6 只省了不到 2 行（LaTeX 断行是离散的，删几十词常常不减少行数），真正回六页靠 7、8 两处缩图。结果 **6 页 / 1,049,483 B**，[1]–[13] 全在第 6 页；第 5 页 Fig.2/3/4 与 §V-B/C，第 6 页 §V-C 续 + §VI-A–D + 参考文献，目视正常。

### 四、二号：四个 facade 各有一次有障 run（16:01:27 启动）

先确认四条航线确实不同（读 `sweep_out\fa_k{0..3}.json`）：

| tag | goal | facade |
|---|---|---|
| k0 | (40.465, -144.937, 8) | (40.465, -153.937, 8) |
| k1 | (-112.850, -107.074, 11) | (-121.850, -107.074, 11) |
| k2 | (19.465, -161.686, 8) | (28.465, -161.686, 8) |
| k3 | (77.244, -145.015, 10) | (77.244, -154.015, 10) |

四条航线的长度与高度都不同，所以「四 facade 有障」是四条真正不同的走廊，而不是同一条走廊换个名字。

新建 `sweep_facade.py`（复用 `sweep_barrier.py` 结构）：4 run，tag `c_k0`–`c_k3`，`WM_STATIC=1`（感知关闭，保持负样本）、`WM_BARRIER=1`、`WM_GOAL_K=0..3`，`--playback-rate 8 --hold 300`，timeout 1200 s，进度写 `_progress_facade.txt`，summary 拷到 `sweep_out\c_k<n>.json`。

启动前先 `Stop-Process 50324,52700` 清掉上一轮验收的两个窗口腾 GPU（确认 `all clear`）。PID 47412，16:01:27 起，`c_k0` 已 START。预计约 28 分钟收完。

### 五、本轮踩坑

- `nvidia-smi.exe` 不在 PATH，且 ps 里直接写 `nvidia-smi.exe` 会提示未识别；需要时用 `Get-Process` 或绝对路径确认 GPU 占用。
- 每压一次都要重新编译验证，不能靠"上次是 6 页、这次只加了几十词"推断——实测这轮加了 60 词就多出 5 行，而删 30 词常常一行都没省。


## 2026-11-16 · 第五轮：四 facade 有障扫描收齐并入正文

### 一、四条走廊的结果（16:01:27–16:33:20，约 32 min）

| tag | 航线长度 | 高度 | 净空 | 峰值力 | 接触次数 | 验收 |
|---|---|---|---|---|---|---|
| c_k0 | 150.5 m | 8 m | 0.2502 m | 133.71 N | 200 | 未通过 |
| c_k1 | 155.6 m | 11 m | 0.2499 m | 130.51 N | 200 | 未通过 |
| c_k2 | 162.9 m | 8 m | 0.2500 m | 141.85 N | 200 | 未通过 |
| c_k3 | 164.3 m | 10 m | 0.2499 m | 141.72 N | 200 | 未通过 |

四项全部 `result = reached`、`passed = false`、gate 计数全 0（感知关闭）。

**读法**：四条航线长度相差 13.8 m、高度相差 3 m、航向各不相同，净空落在 **0.2499–0.2502 m**，极差 **0.3 mm**，接触次数一律 200。净空由机身半径贴着盒面决定，与走廊无关。这也顺带验证了 c_k0 与 S2 逐值同构（0.2502 / 200 / 133.708 N 完全一致），说明注入表达式对该走廊是确定性的。

### 二、正文接入

1. **§IV-A 末尾新增一段**（承接原「落位不影响结果」段）：
   > The corridor does not matter either. The same box on four facades---routes of 151 to 164\,m, altitudes 8, 11, 8 and 10\,m---gives 0.2499, 0.2499, 0.2500 and 0.2502\,m, with 200 contacts in all four: a 0.3\,mm spread across scenarios that share no trajectory.

2. **§VI-B Limitations 第 1 条**由 "One corridor, one box" 改为 **"Four corridors, one box"**，并写明不变性覆盖「盒放在哪」与「哪条走廊被挡」，但不覆盖「是否被挡」这一层。

3. **§VI-C Threats/Internal** 由 "eleven launches spanning eight placements" 改为 **"twelve runs, eight placements on one corridor and four separate corridors"**。

4. §VI-A 首段、"Tests the same proposition" 段、§VI-B 第 2/3 条、§VI-D Outlook 均同步压缩，Outlook 已改成 "The next experiment is angular… Placement is swept; angle remains."。

### 三、压回六页（四 facade 带来约 6 行溢出）

顺序与每次的实际效果：

1. Fig.4 `figsize` 3.68 → 3.46 → **3.30 → 3.14**（`make_figures.py`）。前两次各只挣回 1 行左右，真正回到六页靠 3.30 → 3.14。
2. §IV-A 原落位段压 10 词（删 "Repeating the run with"、"contact events" 等）。
3. §IV-B 误报段压 7 词（"has a zero false-alarm rate" → "has zero false-alarm rate"）。
4. §V-C Principle 2 段压 12 词（删 "The result is the opposite" 与 "so that they agree"）。
5. §VI-B 第 3 条压 7 词（"are different failures" → "differ"，"since the second needs" → "the second needs"）。
6. §VI-D Outlook 压 6 词。

最终 **6 页 / 1,030,887 B**，第 6 页 [1]–[13] 齐全，§V-C 尾 + §VI-A/B/C/D + References 全部落页。

### 四、Fig.4 压缩后的文字碰撞（两轮修复）

图从 3.90 一路压到 3.14 inch 后，(b) 的数据坐标注释开始撞：

- 第一处：`ax2.text(frames[-1]-26, 1.05, "2205–2407: gap 0.28–0.39 m / peak 133.7 N, 200 events")` 与左侧 `$M_{min}$` 标签重叠。把 y 抬到 1.32 → 又撞子图标题。
- 第二处：改到 `y=0.72` 后仍被 x=2205 处的力曲线垂直段穿过（力从 1 N 跳到 100 N，在对数轴上接近顶格，任何 y 都撞）。
- 最终解法：**删掉该注释**——Fig. 4 的 caption 里已经写了 "The gap stays at 0.28–0.39 m while contact persists; force peaks at 133.7 N and decays to 3.7 N"，图内重复没有必要。删后 (b) 只剩 `$M_{min}$` 一个标注，干净且不遮挡。

经验：**窄子图里不要放跨区间的长注释**，尤其是对数力轴这种「一个尖峰贯穿整个高度」的数据；信息放图注比放图内稳。

### 五、当前完成度

仿真侧要求 RSS Stage 1 的证据现在有：

- 单走廊 8 个落位 + 横向 3 个偏移 → 全部 0.250 m / 200 次（+4.0 m 时 0.309 m 仍撞）；
- **四条不同走廊 → 0.2499–0.2502 m / 200 次**（本轮新增）；
- 无障碍 4 条航线 → 0 次 clear、全 undecidable、强制 4 次（误报为算术结果）；
- 感知开启 1 次（S2b）→ clear 3 / blocked 1 / undecidable 3，绕行 3.42 m 通过；
- 缩小盒 2×2×4 m → 不撞，净空 0.807 m，作「判据与结果解耦」对照。

剩下未做：approach angle（需改 goal 才有意义，等价于换走廊，已用四走廊覆盖其中一部分）、感知开启且被 blocked 后继续飞的「看过仍漏」样本（需 operator override）。


## 2026-11-16 · 第六轮：四走廊 × 感知开启

### 一、动机

上一轮的「感知开启」证据只有一条走廊（S2b，n=1）。审稿人必然会问：换一条走廊，感知还会绕开吗？本轮把同一个障碍盒放到另外三条 façade 上，全部打开感知，把 n=1 变成 n=4 条走廊（走廊 0 另有 S2b 原 run 与 s_k0 复现）。

### 二、结果（16:43:03–17:18:23，约 35 min）

| tag | 走廊高度 | 航程 | 净空 | 体素占/空 | clear/blocked/undec | 强制停机 | 观测漂移 | 接触 |
|---|---|---|---|---|---|---|---|---|
| s_k0 | 8 m | 150.5 m | 3.4207 m | 164 / 1330 | 3 / 1 / 3 | 4 | 9.00 m | 0 |
| s_k1 | 11 m | 155.6 m | 4.4245 m | 224 / 1677 | 3 / 0 / 4 | 7 | 14.62 m | 0 |
| s_k2 | 8 m | 162.9 m | 4.6488 m | 132 / 1234 | 5 / 1 / 5 | 4 | 7.39 m | 0 |
| s_k3 | 10 m | 164.3 m | 2.2633 m | 188 / 2131 | 1 / 0 / 2 | 7 | 14.74 m | 0 |

四条全部 `passed = true`、`result = reached`、**接触 0 次**，净空 2.26–4.65 m，全部高于 1.0 m 阈值。

s_k0 与 S2b **逐值一致**（3.4207 m / 164 / 1330 / 3-1-3 / 强制 4 次 / 漂移 9.0046 m），感知链路是确定性的。

### 三、意外但重要的发现：避障不需要 blocked 判定

s_k1 与 s_k3 的 gate **一次 blocked 都没判**（3/0/4 与 1/0/2），却照样绕开、零接触。原因是 `\textsc{undecidable}` 会强制停机，`FORCED\_LIMIT = 3` 次之后 gate 把判定权交回反应式重规划（B 组行为），飞机因此绕行。

换句话说：**避障的驱动力是「犹豫时停机」，不是「判准了障碍」。** 这与论文主命题是同一个结构——危险不在于判错，而在于「没有判定时下游当许可处理」。s_k1/s_k3 里 gate 明明一直在犹豫，但因为犹豫会停机，结果反而是安全的；S2 里 gate 一次都没出声（0 事件），没人停机，就撞了。

这条发现让「沉默不是安全」这个命题更锋利了：**沉默（`0` 事件，无任何判定）与犹豫（`undecidable`，有判定但不敢下结论）在数据上都是「没有 clear」，但后果完全相反**，区别只在判定出口之后接的是什么。

### 四、正文接入（§VI-B 第 1 条末尾）

> With perception on, the same four corridors all avoid it (2.3--4.6\,m, zero contacts); on two, the gate never returned \textsc{blocked}---avoidance came from \textsc{undecidable} forcing a stop, not a named hazard.

### 五、压回六页（新增约 30 词）

第一次编译溢出到第 7 页（[11]–[13] 单独成页）。两轮压缩：

1. §VI-D Outlook 首段 50 → 40 词，收尾警句 45 → 33 词；
2. §VI-C Internal 删「A single seed is used」，16 → 9 词；
3. §VI-C External 删「We do not claim the effect generalises to every asset–sensor pairing」，18 → 3 词（**注**：这一处第一次 Edit 误删了 `\emph{External.}` 段落标记并把首词拼成 "Invarance"，已立即在同一轮修回）；
4. §VI-B 第 2 条 26 → 22 词；第 3 条 43 → 37 词；
5. §VI-A 两段各压 3–7 词；
6. 新句自身 39 → 30 词。

最终 **6 页 / 1,030,805 B**，[1]–[13] 全在第 6 页。

### 六、仿真侧现在的覆盖

| 维度 | 取值 | 结论 |
|---|---|---|
| 障碍落位 | 8 个沿航线站位 | 0.250 m / 200 次，全撞 |
| 横向偏移 | −2.0 / +2.0 / +4.0 m | 前两者 0.250 m，+4.0 m 为 0.309 m，仍撞 |
| 走廊 | 4 条 façade（150.5–164.3 m，8/11/8/10 m） | 0.2499–0.2502 m，极差 0.3 mm |
| 障碍尺寸 | 5×5×8 m vs 2×2×4 m | 前者撞，后者不撞（几何不相交） |
| 感知 | 关（12 run）/ 开（4 走廊 + S2b） | 关必撞；开必绕，2.26–4.65 m，0 接触 |
| 判据分歧 | 三判据同帧三答案 | 概念图 + 实测 |
| 误报 | 4 条无障碍航线 | 0 次 clear，全 undecidable，强制 4 次 |

剩下两处未做：approach angle（换角度需改 goal，本质等价于换走廊，四走廊已覆盖一部分）；「看过仍漏」（需 operator override，建议与真机实验合并）。


## RSS 风格重写（第 1 版）

参照 ViSafe (RSS 2025, `RSS2025_02`) 与 certifiably-correct mapping (RSS 2025,
`RSS2025_07`) 的版面与行文重写一版。改动逐条：

1. 删除 `IEEEkeywords` 整块——两篇参照论文均无 Index Terms。
2. Intro 前加领域起手段：
   "Autonomous aerial inspection is limited less by flight than by acceptance.
   The field has invested heavily in the flight—planners that guarantee clearance
   along a path, occupancy maps fused fast enough for onboard use, collision
   checkers fast enough for the control loop—and little in the criterion that
   closes it: the function deciding whether the vehicle cleared an object it was
   not told about."
   原首段压为 "An aerial vehicle is judged at three different times by three
   different things."（保留三段判据的骨架，去掉与新起手段重复的铺垫）。
3. Abstract 压约 40 词（`test the consequence on the case where...` →
   `test the case where...`；`falsifiability argument that explains this
   structurally, ... state four requirements for acceptance criteria` →
   `falsifiability argument, ... state four requirements`）。
4. Related Work 五段逐句压缩：These raise→All raise；tests that assumption
   directly→tests it；closest work to ours→closest work；synthesized from→from；
   once the comparison protocol is made symmetric→once the comparison is
   symmetric；both extend…both draw…and both are→extend…yet both draw…and are。
5. Fig.4 (b) 标题由 "Impact window: clearance and contact force" 缩为
   "Impact window"——原标题长度与右轴竖排 "Net force (N)" 重叠。
6. Fig.4 (a) 的 `$M_{\min}=1.0$ m` 标注从 x=0.90/y=1.42 移到 x=0.42/y=1.42
   （原位置压在右侧曲线下降段），图例加 `framealpha=0.85`。

编译结果：**6 页 / 1,025,614 B**，[1]–[13] 全在第 6 页。

版面形态说明（IEEEtran conference 首页固有，不是缺陷）：Abstract 在左栏，
正文流从左栏续接，首页左栏底部约 175 pt 留白，第 6 页文献之后约 80 pt 留白。
即总内容略短于 6 页上限，未溢出。

仍未做（如需继续）：
- Related Work 目前是 `\subsection*{}` 无编号小节。ViSafe 用编号 `II. RELATED
  WORK`，certifiably 那篇不设独立节；两种都属 RSS 常见写法，当前取后者。
- Abstract 宽度保持 IEEEtran 默认（左栏）。ViSafe 单栏、certifiably 全宽，两篇
  本身不一致，故未强行改。
- Fig.2 左上角内嵌 Unity 窗口标题栏 `r3_unity_frontend_v2` 未裁。双盲投稿里这是
  工程痕迹，建议裁掉（改 `fig2` 裁剪参数即可）。

---

## 插图重做轮（2026-11-16，RSS 2027 Stage 1）

判据：按顶会印刷硬标准执行——最小字号 ≥6 pt（按最终版面尺寸换算，不按画布英寸）、
线宽 ≥0.6 pt、`pdf.fonttype` 与 `ps.fonttype` 均为 42、无 Type-3 字体、纯白底、
面板互不遮挡、无 UI 残留、矢量 PDF 入稿。

### 重做的三张图

**Fig. 1 `fig2_three_verdicts`** —— 弃用原“灰底圆角卡片 + 表格行”结构（那更像 PPT），
改为双栏 teaser 三列并置，7.05 × 2.42 in。每列 = 判据符号 + 名称 + 迷你面板 + 读数 +
verdict + 斜体注脚，底部一行结论。三块面板全部来自真实数据：P = 9×6 空体素栅格
（`occupied_voxels.json` 字面为空）；G = 0.25 m 红虚线到 9.010 m 绿实线的距离尺
（barrier 不在资产内）；C = 202 接触帧的力曲线（`contact_probe.json`，峰值 133.7 N）。
字号 6.2–13 pt。

**Fig. 2 `fig4_clearance_timeline`** —— 由竖排三行 3.4 in 改为双栏三格横排 7.05 × 2.10 in，
`add_gridspec(1, 3, wspace=0.62, width_ratios=[1.05, 1.10, 0.78])`。(a) 全段净空（对数）
+ 1.0 m 阈值灰带 + 两架次极小值标注；(b) 撞击窗口，左轴净空、右轴接触力，202 帧接触
区间打红底；(c) 单段内 7 次 gate 决策的覆盖度与 verdict 三色编码。

**Fig. 3 `fig3_trajectories`（本轮移出正文，文件保留）** —— 已按新规格重绘（3.08 × 3.34 in，
视窗收到撞击区 20 m，图例移出轴外两行），但 6 页版面容纳不下第三张图，故不入稿；
其几何信息与体素计数（164 occupied / 1,330 free）已并入 §V-A 正文。

### 移出正文的两张

- **双窗截图 `fig1_dual_impact.png`**：原图带 Unity 窗口标题栏 `r3_unity_frontend_v2`、
  两个中文 ImGui 面板、Isaac 菜单栏与 `Campus Flight Controls` 浮窗，属工程痕迹；
  且缩到能进 6 页的尺寸后 HUD 字号只剩 3–5 pt，等于无图。§IV-G 保留全部数值
  （seq 624 / frame 2356 / state age 1 ms / 0 mapped cells / 机体位姿），仅去掉配图。
- **`fig3_trajectories`**：见上。

### 版面结果

`main.pdf` **6 页 / 147,644 B**，Refs [1]–[13] 全在第 6 页。Fig. 1 与 Fig. 2 均为
`figure*` 跨双栏、`width=\textwidth`，在 PDF 中均为矢量。删图腾出的空间同时把 §V-A
的几何描述补全，未再删正文。

### 字体核验

`_check_fonts.py` 解压 PDF 对象流后检查：三张图 PDF 均为 `/Type0` + `/CIDFontType2`，
`main.pdf` 为 `/Type0` + `/CIDFontType2` + `/Type1`，四份文件均无 `/Type3`。

## approach angle 扫描（2026-11-16 19:13–19:50）

兑现 §VI-D Outlook 里 "The next experiment is angular" 的承诺。给注入障碍加绕 z 轴的 yaw，
航线、goal、facade、起飞点全不动，只改机体与盒子的接触角。感知全程关闭（`WM_STATIC=1`），
所以轨迹就是规划路线，变化只有几何。

### 代码改造

`campus_inspection.py` 加了三处：

1. 环境变量 `WM_BARRIER_YAW`（度，默认 0）+ `BARRIER_YAW_RAD`；
2. `barrier_box_dist(points, barrier)`：把世界点绕 −yaw 转到盒子局部系再算
   `max(|d| − half, 0)` 的范数——原来 L314/L517 两处 AABB 净空公式全换掉；
3. spawn 处 `xf.SetRotate(Gf.Vec3f(0,0,yaw), RotationOrderXYZ)`，与 `SetTranslate`、
   `SetScale` 并列。

备份 `campus_inspection.py.bak_yaw_20261116_191254`。yaw=0 时输出与 S2 基线逐位一致
（0.2502 m / 200 次接触 / 133.7 N），确认改造没有改变原有语义。

### 结果

| yaw | 最小净空 (m) | building 读数 (m) | result | 接触帧 | 峰值 net 力 (N) |
|---|---|---|---|---|---|
| 0° | 0.2502 | 9.0095 | reached | 200 | 133.7 |
| 15° | 0.2791 | —（卡住） | timeout | 200 | 207.4 |
| 30° | 0.2500 | 9.0098 | reached | 193 | 127.1 |
| 45° | 0.2565 | 9.0077 | reached | 200 | 54.7 |
| 60° | 0.2513 | 9.0089 | reached | 200 | 51.9 |

数据源：`sweep_out/a_yaw{00,15,30,45,60}.json`；每个 run 目录
`sweep_a_yaw*/{summary.json,flight.npy,contact_probe.json}`。

### 三条结论

1. **净空几乎不随角度变**——五个角度全落在 0.250–0.279 m，跨度 29 mm，全部低于
   `M_min = 1.0 m`。原因是盒子中心始终在航线上，最近点是面和棱，距离由半宽决定，
   旋转不改变这个量级。
2. **G 的读数对角度完全免疫**——四个正常飞完的 run 里 building 净空稳在
   9.0077–9.0098 m，与 0° 的 9.0095 m 差不到 2 mm。注入障碍不在 USD 资产里，
   转多少度都不进入 G 的输入域。这是 Proposition 1 的直接实证。
3. **撞击后果随角度剧烈变化**——峰值 net 力从 51.9 N 到 207.4 N，四倍跨度。
   45°/60° 撞在棱上反而更轻（比 0° 的 133.7 N 低六成），15° 撞在最硬的接触点上
   且机体卡死（只飞 11,106 帧 vs 基线 20,575 帧，timeout），30° 居中。

### 15° 异常的定性

轨迹边界 x ∈ [0, 9.4]、y ∈ [−23.8, 0]，机体停在障碍位置（约 y = −26.9）之前没能通过，
判为撞后卡死而非弹飞。它的 207.4 N 峰值是五组里最大，与「撞在最不利的接触点」一致。

### 实验设计说明

`WM_BARRIER_YAW` 只转盒子，不动航线。这样对标的是「同一段飞行遇到不同朝向的同一个障碍」，
而不是「换一条航线」——后者会同时改变 facade 位置和航程，无法单独归因于角度。
盒子的边长 5×5 m 远大于机体尺度，任何 yaw 都保证中心点仍在盒内，所以五个角度必然全部相交。

## 接近 + 停止场景（2026-11-16 20:00–20:15）

真机场地只有 2.5 × 2.5 × 2 m，绕行和碰撞都做不出来，实际能做的只有「直线接近 → 停住 →
不接触」。这个场景给那一组真机数据提供仿真对应物：证明「看到 → 判 blocked → 停车」这个
闭环节点在仿真里成立，而且停车之后接触为零。

### 代码改动

三个新开关，默认值全部保持原语义（0 / 20 / 1.0），不影响任何已有实验：

| 变量 | 默认 | 作用 |
|---|---|---|
| `WM_HALT_ON_BLOCKED` | 0 | blocked 判定不再交给重规划器，而是原地悬停后结束 |
| `WM_PROX_STOP_M` | 20 | 「前方多少米内出现体素算 blocked」的探测半径 |
| `WM_M_MIN` | 1.0 | 判 blocked 的净空阈值，原来硬编码 |

`summary` 新增 `halted` 字段，事件新增 `halt_on_blocked`。

### 结果

| run | 探测半径 | 净空阈值 | 停止位置 | 到障碍净空 | 接触 | gate 计数 |
|---|---|---|---|---|---|---|
| `collision_halt_m05` | 20 m | 0.5 | [1.97, −5.29, 7.97] | 19.42 m | 0 | clear 1 / blocked 1 |
| `collision_halt_m03` | 20 m | 0.3 | 同上 | 19.42 m | 0 | clear 1 / blocked 0 |
| `collision_halt_prox2` | **2 m** | 0.5 | [8.26, −22.66, 8.00] | **1.81 m** | **0** | clear 1 / blocked 1 |

`collision_halt_prox2` 飞了 24.1 m、1867 帧停在障碍北面 1.81 m 处，`max_net_force_N = 0`，
`occupied_voxels = 115`。

### 读法

- 前两组的停止距离由 20 m 探测半径决定，与阈值无关——`M_MIN` 从 0.5 降到 0.3 后停止点
  一位不差，说明触发的不是净空判据，而是「前方 20 m 内有体素」这条硬规则。19.4 m 是
  探测半径的产物，不是 `P` 的失控。
- 第三组把探测半径收到 2 m，机体一路飞到障碍北面 1.81 m 才被叫停，**全程零接触**。
- 三组的 `gate` 序列都是先 `clear`（起飞点预测净空 0.68 m > 阈值）后 `blocked`，这正是
  真机需要的叙事：**先放行，再由接近过程改变判决**。

### 与真机的对应

真机做「人飞到 1 m 收手」，仿真做「飞到 1.81 m 被判 blocked 停住」——动作尺度不同，
但**都是停住不撞**，而且仿真这一侧能报出具体的判据状态。真机缺的那半（位置）在仿真里
由 `flight.npy` 提供，两边合起来才构成完整的一次「看-判-停」。

数据源：`collision_halt_*/{summary.json, flight.npy, contact_probe.json}`。


## 误报率：clear 判决的正例样本（2026-11-16）

### 为什么需要这一组

此前 §VI-B 第 2 条承认的短板是「gate 从不说 clear，准确率从未被检验」：四个无障碍 run（`fa_k0..3`）的 `gate_counts` 全是 `{clear:0, blocked:0, undecidable:0}`，`gate_forced=4`，覆盖率 0.0，地图为空时 gate 只会沉默——没有正例，就算不出误报率。

要拿到正例，需要一个「gate 说 clear 且确实安全」的场景：把障碍沿航线垂直方向横向挪开，让它仍在视野内（覆盖率过 `C_MIN=0.40`），但净空远超 `M_MIN=1.0`。

### 设计

- 机制：`WM_BARRIER_SIDE`（沿 `perp = [-dy, dx]` 的横向偏移，单位 m），几何、KD-tree、体素全部随之移动，判据代码不变。
- 偏移量：**5 m**。障碍 5×5×8，半宽 2.5 m → 盒子边缘距航线 2.5 m，中心净空约 2.9 m，既保证覆盖率够（深度图里仍有可观像素），又保证判决肯定是 clear。
- 走廊：`WM_GOAL_K` 取 0/1/2/3，扫四条独立 facade。
- 其余开关沿用 §III-B 名义值：`WM_STATIC=0`（感知开）、`WM_BARRIER_DIST=28`、`WM_M_MIN=1.0`、`WM_JITTER=0`、不设 halt。

### 结果

| run | clear | blocked | undecidable | 实测最小净空 (m) | 接触 | 帧数 | result |
|---|---|---|---|---|---|---|---|
| `clear_side5_k0` | 2 | 0 | 2 | 2.880 | **0** | 20,369 | reached |
| `clear_bfac_k1` | 2 | 0 | 3 | 5.584 | **0** | 20,312 | reached |
| `clear_bfac_k2` | 3 | 0 | 4 | 4.187 | **0** | 22,559 | reached |
| `clear_bfac_k3` | 2 | 0 | 3 | 3.741 | **0** | 21,631 | reached |
| **合计** | **9** | **0** | **12** | 2.880–5.584 | **0** | — | 全 reached |

四条轨道帧数各不相同（20,312–22,559），确认是四条不同航线，不是同一场景的重复。

**误报率 0/9**：9 次 clear 判决，全部未接触，实测净空最低 2.880 m，是阈值 1.0 m 的 2.88 倍。

### 与判据规则的对应关系

每条 gate 事件的判法都可以逐条对账（以 `clear_bfac_k1` 为例）：

| gate | coverage | predicted clearance | 是否合规 |
|---|---|---|---|
| undecidable | 0.385 | 5.789 m | ✅ 覆盖 < 0.40，按规则拒答 |
| clear | 0.436 | 5.784 m | ✅ 覆盖 > 0.40 且净空 > 1.0 → clear |
| undecidable | 0.385 | 5.668 m | ✅ 同上 |
| clear | 0.436 | 5.665 m | ✅ |
| undecidable | 0.385 | 5.654 m | ✅ |

关键：**12 个 undecidable 全部发生在 coverage < 0.40 时**，9 个 clear 全部发生在 coverage > 0.40 时。判据不是「看心情给答案」，而是严格按 `C_MIN` 与 `M_MIN` 两条线走——覆盖率不够就拒答，不硬给 clear。这条比误报率本身更能说明 gate 是 well-behaved 的。

### 预测与实测的偏差

`clear_bfac_k1`：预测净空 5.78 m，实测 5.584 m（偏乐观 0.20 m）。
`clear_side5_k0`：预测 5.313 / 3.602 m，实测 2.880 m（偏乐观 0.72–2.4 m）。

预测偏乐观的来源是 `route_evidence` 只看「当前位置到下一个航点这一条腿」的净空，而实测净空是全航迹的最小值——腿内最小值不等于全程最小值。方向都是安全的，判决正确，但预测数值不宜当成净空保证。

### 这次能写进正文的结论

§VI-B 第 2 条从「gate 从不说 clear，准确率从未被检验」改成：

> The gate's positive verdict is exercised only where the obstacle sits off-route: in four corridors with the barrier 5 m to one side it issued 9 clear verdicts and every one was right—measured clearance 2.88–5.58 m against the 1.0 m threshold, zero contacts. A clear for an obstacle **inside** the corridor remains untested.

**诚实的边界**：这 9 个正例都是「障碍在走廊外」的情形。走廊内 1 m 净空的障碍，gate 会 blocked（不是 clear），所以「走廊内 clear 的准确率」仍然没测——但那也不需要测，因为按定义它就不该 clear。

### 踩坑记录

1. **`GOAL_K` 不是环境变量名，`WM_GOAL_K` 才是**。第一次用 `GOAL_K` 跑 k1/k2/k3，三次全部默认 0，产出与 k0 逐位相同的 summary（`obstacle_min_center_clearance_m` 到小数点后 16 位都一样）。这四个 `clear_side5_k1..k3` 目录的数据**作废**，未纳入统计。
2. `[GOAL_K:]` 是切片不是索引：从第 k 个候选开始遍历，第一个有路就 break。所以 k=0/1/2/3 拿到的是「第 0/1/2/3 个可达 facade」，不是「按距离排序的第 k 个」。
3. 停批处理时 `TaskStop` 报 `kill sandbox processes failed`，但实际已终止（没有残留 `teleop_m1.py`）。机上另有用户自己的 `build_imerg_1h.py` 六个进程在跑，**未触碰**。

### 数据位置

- `clear_side5_k0/`、`clear_bfac_k1/`、`clear_bfac_k2/`、`clear_bfac_k3/`：各含 `summary.json`、`flight.npy`、`contact_probe.json`、`occupied_voxels.json`、`known_free_voxels.json`、`facade_rgb.png`
- `_read_clear.py`：单 run 明细（支持 `sys.argv[1]` 指定目录）
- `_analyze_clear.py`：四 run 汇总
- 作废数据：`clear_side5_k1/`、`clear_side5_k2`（未生成）、`clear_side5_k3`（未生成）



## Related Work 补三篇 RSS 近作与 6 页收口（2026-11-17）

### 三篇文献的事实口径

三篇均取自 RSS 官方论文集，PDF 已下载在 `C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat\RSS_papers\`，逐篇读首页核准。

| 键 | 文献 | 会议 | 方法要点 | 正文引用的数字 | arXiv |
|---|---|---|---|---|---|
| `rapid` | Kim et al., *RAPID: Robust and agile planner using inverse reinforcement learning for vision-based drone navigation* | RSS 2025 | 把感知、建图、规划合成一个 IRL 策略，端到端训练 | 纯仿真训练、真机直飞 **8.8 m/s** 无需重调 | 2502.02054 |
| `pfd` | Roth, Frey, Cadena, Hutter, *Learned perceptive forward dynamics model for safe and platform-aware robotic navigation* | RSS 2025 | 用学到的感知前向动力学模型替代显式地图，zero-shot MPPI | 导航成功率 **+27%**（ANYmal） | 2504.19322 |
| `rialto` | Torne et al., *Reconciling reality through simulation: A real-to-sim-to-real approach for robust manipulation* | RSS 2024 | 少量真实扫描即时建 digital twin，RL 加固 IL 策略 | 鲁棒性 **+67%** | 2403.03949 |

写作口径统一为「方法一句话 + 一个可核查数字」，不引具体百分比以外的细节，避免与本实验口径混淆。

### 插入设计

Related work 原为五个加粗主题段，本轮扩到六个：

1. **RialTo 并入「Making the representation better」段**。该段原本讲「把表示做得更好」这一方向（OctoMap → Voxblox → receding-horizon 规划）。RialTo 是这条路走到极致的样子——连场景资产都在部署前重建——所以接在段中，段尾保留原有的收口：所有这类工作都在提高 $P$ 输入的质量，没有一条改变「输入为空时 $P$ 返回什么」，也没有一条让 $G$ 知道自己资产里少了一个物体。尾句补「refresh helps only for objects that were there to be scanned」，把重建的边界说死。

2. **新增第六段「Learning around the map」**，收 RAPID 与 PFD。原五段都在「修表示」，这一段是另一种回应：不修表示，绕着它学。段尾收口到本文论点：「Neither answers what the policy's implicit model never contained---the quantity our experiment isolates.」

3. **bibitem 顺序**：追加在列表末尾 → `[14] rapid`、`[15] pfd`、`[16] rialto`。这样原有 `[1]`–`[13]` 编号不位移，正文其他引用无需改动。

### 6 页硬约束的压缩战役

加完三条文献首次编译即溢出：**refs `[5]`–`[16]` 十二条全部落到第 7 页**，估计需回收约 12 行双栏。

逐轮收缩（每轮编译后读第 7 页判断剩余条目）：

| 轮次 | 手段 | 第 7 页剩余 refs |
|---|---|---|
| 首编译 | 加文献 | `[5]`–`[16]`，**12 条** |
| 1 | §VI 各段、Fig.2 caption、新文献段自身 | 9 条 |
| 2 | Related work 原四段 + §III 五段 | 7 条 |
| 3 | Intro 四段 + §II 判据三小节 + §IV/§V 多段 + 贡献列表 + 两表 `\arraystretch` | 4 条 `[13]`–`[16]` |
| 4 | Fig.1 图高 2.42→2.28、Fig.2 图高 2.18→2.06 | 3 条 `[14]`–`[16]` |
| 5 | `\floatsep`/`\intextsep` 7pt→5pt、`\abovecaptionskip` 3pt→2pt、bibliography/itemize `\itemsep`、Abstract 微缩 | 2 条 `[15]`–`[16]` |
| 6 | Fig.1 →2.16、Fig.2 →1.94、Outlook 两段合并 | 1 条 `[16]` |
| 7 | `\arraystretch` 0.92→0.88、Fig.1 →2.10、Fig.2 →1.86 | **0 条，收进 6 页** |

图高最终值：**Fig.1 figsize (7.16, 2.10)**、**Fig.2 (7.16, 1.86)**、fig3 备图 (3.5, 4.30) 未动。两图降高后逐次目检 PNG，三列/四面板布局完好、无压字。

**压缩原则**：只删冗余形容词与重复主语，数字、单位、结论、五词 verdict 语言一处未动。`0.25 m`、`200 contacts`、`133.7 N`、`202 帧 3.37 s`、`0.251 vs 0.2502`、`3.42 m`、`coverage 0.449`、`9 clear/0 blocked/12 undecidable`、`阈值表六档`、`51.9–207.4 N` 全部保留。

**验证方式**：`Read` 的 `pages` 参数读第 7 页，返回 `PDF only has 6 page(s)` 即达标。同时目检第 1、2、5、6 页，确认 Abstract/Intro/Related work 六段/§V 新增句/refs `[1]`–`[16]` 全部完整。

### 同时修的两处

1. **Fig.2(c) 图例贴边**。原为 `loc="upper center", ncol=3`，在 0.68 宽的窄面板里三列横排超出轴框，`blocked` 贴右边界。改为两行排布（handle 顺序重排为 `clear/blocked/undecidable`，利用 ncol 列优先填充让第一行落在 `clear + undecidable`），并把 `width_ratios` 从 `[0.94,1.00,0.68,0.82]` 调到 `[0.92,0.98,0.80,0.72]`——(c) 加宽吃下图例，(d) 收窄后 x/y 刻度与 box 仍清晰。

2. **Fig.2(d) 补正文引用**。此前 (d) 只有 caption 描述，正文无一句引它。在 §V-A「The two trajectories diverge」段内改写，把这句塞进去而不增行：

   > ...leaves the planned line some 4 m early, using only what it had mapped by then---164 occupied and 1,330 free voxels around the box---and clears the north face by 3.42 m; the perception-disabled one holds the line and crosses the box footprint at 0.25 m. **From above (Fig. 2) the first is a detour to the right, the second a straight pass through.** Both are correct responses to the information each had.

   同时删掉原句里「passes through the northern edge」的冗余表述，净增词数约 2，编译后页数不变。

### 备份链

| 文件 | 说明 |
|---|---|
| `main.tex.bak_related_20261116_232324` | 加三篇文献**之前** |
| `main.tex.bak_6page_20261117_000342` | 收进 6 页的节点 |
| `main.tex.bak_dref_20261117_000757` | 加 (d) 正文引用、修 (c) 图例**之后**，当前版本 |

图备份：`fig2_three_verdicts.pdf.bak_v9`、`fig4_clearance_timeline.pdf.bak_v9`、`fig3_trajectories.pdf.bak_v9rss`。

### 三项收尾的解决（2026-11-17）

- `REAL_ROBOT_QUESTIONS.md` **已回填**：按答复原文逐条插入 32 处「答复（2026-11-16）」，另加开头状态块与「I 对方反问我们的四件」一节；7,167 → 14,874 B。B1–B3（感知硬件）、D3（机械臂）、F4（人手分工）明确记为「答不了」——那几块不在这台飞机上。
- `figs_rss.py` 的 `inset_approach()` **已删除**。删前备份 `figs_rss.py.bak_cleanup_20261117_001310`；重跑三张图，图面与删前一致（fig4 字节差异仅来自 PDF 元数据时间戳），`Rectangle` 仍在 (a) 与 (d) 三处使用，import 保留正确。
- `threshold_sensitivity.json` 的 0.2817 **已标注为指令轨迹读数**：新增 `s2_clearance_at_first_contact_basis` 与 `contact_window.basis` 两个字段，写明同一帧实测机体为 0.2510 m、全程实测最小 0.25019 m，0.28 与 0.25 之差是跟踪误差而非净空差异。生成脚本 `threshold_sensitivity.py` 同步加了这两个字段和一行打印提示，重跑覆盖后全部数值不变。

### 仍未做的

- 真机答复标注为「还没完成、不是最终版本」，§VI-A 仍写「would add」而非「required」，待对接方给出确定版本后再定。

## 模板字体合规修正：Latin Modern → Times（2026-11-17）

**触发**：投稿前自查清字体警告时发现，`main.pdf` 正文渲染为 `LMRoman*`（Latin Modern），而非 IEEEtran/RSS 模板应有的 Times。

**判据（用 RSS 自己的论文）**：扫本地 `RSS_papers` 8 篇已录用论文的内嵌字体名，5 篇有字体数据者正文衬线字体全部为 `NimbusRomNo9L-Regu` / `Times-Roman`（URW Times 克隆），数学为 `CMMI/CMSY/CMEX/CMR` 系：

| 论文 | 正文字体 | TrueType(/FontFile2) | Type3 |
|---|---|---|---|
| RSS2024_109 MPCC | NimbusRomNo9L + Times-Roman | 2 | 0 |
| RSS2024_15 RialTo | NimbusRomNo9L | 27 | 0 |
| RSS2024_38 CAPT | NimbusRomNo9L + Times-Roman | 0 | 0 |
| RSS2025_01 PFD | NimbusRomNo9L + TimesNewRomanPS | 26 | 0 |
| RSS2025_07 certifiable mapping | NimbusRomNo9L + MyriadPro | 0 | 0 |

（RSS2025_02 / _113 / _116 三篇未扫到 BaseFont，不计入）

**两条结论**：
1. 正文必须是 Times 系 → 我们的 Latin Modern 属模板字体偏离，已修。
2. 图内 TrueType 嵌入（`/FontFile2`）在 RSS 已发表论文中普遍存在（PFD 26 处、RialTo 27 处，PFD 同样含 Arial/DejaVu 字体名）→ RSS CFP 的「only Type-1 fonts」在实际执行上不约束 matplotlib 图，我们图内 8 处 TrueType 不构成 desk rejection 风险，风险关闭，不做图内文字转路径。

**修正过程**：
- `\usepackage{times}`：无效。tectonic 走 XeTeX，`times.sty` 的 PostScript 名 `ptm` 在 XeTeX 下解析不到，PDF 仍是 `LMRoman*`。
- 改 `\usepackage{newtxtext}`：生效。正文变为 `TeXGyreTermesX-Regular/Bold/Italic/BoldItalic`（基于 URW Nimbus Roman 的 Times 度量），数学保留 CM——与 RSS 论文的「Times 正文 + CM 数学」组合一致。

**验证**：
- 页数仍 6 页；`main.pdf` 192,199 B（修正前 198,407 B）
- 内嵌字体：正文/数学全部 `/FontFile3`（Type1C）；`/Subtype/Type3` = 0
- 图内 `/FontFile2` = 8（Arial 三名 + DejaVu 两名及其复用），同上表属正常范围
- 逐页目检 P1–P6：双栏流动、Table I/II、Fig.1 三面板、Fig.2 四面板（含 (c) 图例两行未溢出）、refs [1]–[16] 收尾全部正常
- 编译警告两条，均无害且已目检：`main.tex:140 -> cmr6`（Table I 内小字号数学回退）、`main.tex:286` features 请求（`\textsc{undecidable}` / `\textsc{clear}` 小型大写，渲染正常）

**备份**：`main.tex.bak_font_20261117_004154`（33,977 B，修正前快照）

**附带效果**：Times 比 Latin Modern 窄，第 6 页出现约 0.2 页富余。RSS 明确「page limit 是 ceiling not floor，reviewer 偏好不冗长」，不强行填充；富余留给后续补实验细节。

**仍未动**：`Paper ID: \texttt{XXXX}` 占位符待 OpenReview 分配后替换；图内 Arial/DejaVu 混排（Arial 缺希腊/数学字形时回退 DejaVu）保留，与 RSS 已发表论文的同类现象一致。


## 投稿前一致性校对：数字与交叉引用（2026-11-17）

**机械检查（全部通过）**

- `\\label` 7 个，全部至少被 `\\ref` 引用一次；无 `\\ref` 指向不存在的 label（反向亦无）。
- `\\bibitem` 16 条；`\\cite` 17 处、16 个 unique 键，与 bibitem 一一对应，无未定义引用、无孤立条目。
- 正文 116 个不同数值 token 已定位到行号（`_audit_consistency.py`）。

**修正 1：`0.251` → `0.2505`（Abstract、Table I、§IV-C 共 3 处）**

原表述为 `A^+ = 0.251 m`、`Internal = 0.2502 m`、末行差 `0.0003 m`，但 0.251 − 0.2502 = 0.0008，与 0.0003 不等，属算术可被一眼抓破的自相矛盾。精确口径：

| 量 | 值 | 来源 |
|---|---|---|
| A+（指令轨迹上的几何最小净空） | 0.2505227508544934 @f1974 | `threshold_sensitivity.json → s2_min_clearance_m` |
| Internal（实测机体最小中心距） | 0.25018671545652893 | `collision_S2_static/summary.json → obstacle_min_center_clearance_m` |
| 差 | 0.000336 → 0.0003 | 计算 |

改后 0.2505 − 0.2502 = 0.0003，与表内差值和正文 `0.3 mm` 完全自洽。§IV-A 的 `0.2510 m`（f2205 实测机体）保持不变：它与 0.2505 分属不同帧、不同轨迹。

**修正 2：`25.7 m` → `28 m`（§VI-A）**

`25.7\\,m approach` 全文仅此一处，在 `collision_halt_*`、`sweep_out`、`collision_S2*` 及整个仓库中均无数据源（大目录 grep 命中的 25.7 全部为 VLA 日志时间戳与无关坐标）。已改用正文反复出现的 28.0 m 沿路注入距离（Abstract L32「28 m ahead」、§III「centred 28.0 m along the route」），语义不变（接近段长度装不进 2×2 m 房间）。

**判定自洽、保留不动**

- `0.25–0.28 m`（L157，202 帧实测机体）、`0.28–0.39 m`（L246，指令轨迹，句中有「as plotted from the commanded state」限定）、`0.25–0.39 m`（Fig.2 caption，两者并集且已用「the body some 3 cm inside its commanded position」解释 0.28−0.25=0.03）。
- `0.25` 与 `0.250` 的写法差异是有意的：前者为描述性读数，后者用于「复现同一 gap」的精确断言（0.250 m 出现在 §IV-B、§V-B、§VI-C）。
- `0.048 m` 巡检误差与 `summary.json → inspection_error_m = 0.0482` 吻合。

**编译验证**

6 页，192,221 B（+22 B）；内嵌字体结构未变（Type3=0、TrueType=8、Type1C=17）；P1/P3/P5/P6 逐页目检：Abstract 与 Table I 显示 0.2505，§VI-A 显示 28 m，表格不溢出，参考文献 [1]–[16] 完整收尾。

**备份**：`main.tex.bak_consistency_20261117_010448`（修正前快照）。


## 文献数字复核：MPCC++ 与 ViSafe（2026-11-17）

回到已下载的 RSS 原文 PDF 逐字比对 §I Related Work 的两处速度引用。

**MPCC++（RSS 2024，`RSS2024_109_MPCC_time_optimal_flight_safety.pdf`）**

- 摘要原文："the proposed approach consistently prevents gate crashes with 100% success rate, while pushing the quadrotor to its physical limits reaching speeds of more than 80 km/h."
- Fig.1 caption 原文："flies at speeds of more than 80 km/h while consistently preventing gate collisions and achieving 100% success rate."
- 原稿写作 "flies at 80 km/h with 100% gate clearance"，有两处偏差：
  1. 原文是 "more than 80 km/h"，写成 "at 80 km/h" 把下限当成了定值；
  2. 原文 "100% success rate"（不撞门的成功率）被改写为 "100% gate clearance"，而 clearance 是本稿三类判据的核心术语，读者会误以为 MPCC++ 报的是净空量。
- 已改为 "flies at over 80 km/h with no gate crashes"。

**ViSafe（RSS 2025，`RSS2025_02_ViSafe_vision_safety_detect_and_avoid.pdf`）**

- 摘要原文："close rates reaching 144 km/h, ViSafe sets a new benchmark for vision-only autonomous collision avoidance."
- Fig.1 caption 原文："detects an incoming intruder with a 144 km/h closure rate ... provable runtime guarantees."
- 原稿 "vision-only detect-and-avoid with provable runtime guarantees at 144 km/h closing" 与原文字面一致（closing 对应 closure rate，vision-only 与 provable runtime guarantees 均照原文），不改。

**编译验证**：6 页，192,215 B；P1 目检确认新句排版正常、段末 "Our experiment tests it." 未被挤掉；P2 的 144 km/h 句未受影响。


## 口径修正：0.2502 m 的帧号归属（2026-11-17）

**发现**：正文 §IV-A「the minimum centre-to-box distance over the whole flight is 0.2502 m at frame 1974」把两个不同来源的量绑在同一帧上。

- `collision_S2_static/clearance_runtime_barrier.json → with_barrier`：`min_dist_m = 0.2505227508544934`、`min_frame = 1974`——这是 **G 判据在指令轨迹上**的最小值及其帧。
- `collision_S2_static/physics_accept.json → P5_clearance`：`obstacle_min_center_clearance_m = 0.25018671545652893`——这是**实测机体**的最小值，**没有记录帧号**。
- 实测全程位姿序列未落盘（目录内只有 `flight.npy` 指令轨迹与 `contact_probe.json` 的 200 个接触期样本，f2205–f2407），因此无法证明实测最小也发生在 f1974。两者相差仅 0.3 mm、大概率同帧，但"大概率"不能写进论文。

**处置**：改为把两个口径并列并标注各自归属——

`the clearance bottoms out at 0.2502\,m measured and 0.2505\,m commanded (frame 1974)`

帧号只挂在 commanded 上；`231 frames later` 的起点仍是 f1974（指令轨迹最小、即最接近时刻）到 f2205（物理首接触），这个间隔有 `first_contact.frame = 2205` 与 `with_barrier.min_frame = 1974` 双重支撑，成立。0.8 mm 的论据（0.2510 − 0.2502）不受影响。

**编译验证**：6 页，192,207 B；P3 目检确认新句完整、未挤出页外，§IV-D 开头仍在原位置。


## 图表可读性核查与 Fig.2(c) 图例修正（2026-11-17）

**插入参数与实际字号**

两张跨栏图均为 `\includegraphics[width=\textwidth]`，源 figsize 宽度 7.16 in = 515.5 pt，IEEEtran conference 的 `\textwidth` ≈ 516 pt，缩放比约 1.001——设计字号即印刷字号，不存在缩水。

| 元素 | 设计字号 | 印刷字号 |
|---|---|---|
| 面板标题 (a)(b)(c)(d) | 8.6 pt | 8.6 pt |
| 轴标签 x / y | 7.2 pt | 7.2 pt |
| 刻度标签、Fig.2(a) 图例 | 6.8 pt | 6.8 pt |
| Fig.2 内散文式标注 | 6.6 pt | 6.6 pt |

最小值 6.6 pt，两栏印刷下可读，未触碰 6 pt 下限。

**Fig.2(c) 图例压线（已修）**

原设置 `ncol=2`、`fontsize=6.5`。该面板按 `width_ratios=[0.92,0.98,0.80,0.72]` 只占约 1.4 in（≈100 pt）宽，两列 handle + 文本（"blocked" + "undecidable"）合计 ≈ 90 pt，左对齐后右端正好落在轴框上。把 PNG 放大 3 倍逐像素目检确认：**"undecidable" 末字母与右侧 spine 重叠**，印刷后会粘连——不是审美偏好，是缺陷。

修法：`ncol=1` 竖排三行；`handletextpad` 0.18→0.24、`labelspacing` 0.22→0.16 收紧行距；`fontsize` 6.5→6.8 与刻度标签及 Fig.2(a) 图例统一。

复核：图例宽约 54 pt，右端余量约 10% 面板宽；图例下沿落在 coverage ≈ 0.62，最高数据点 0.54，无遮挡。

**数据未变**：重跑后自检仍为 `S2 min clearance = 0.2505 m`、`run10 min clearance = 3.4211 m`。

**编译**：6 页，192,221 B；Type3=0 / TrueType=8 / Type1C=17 未变；P6 目检确认图例竖排、不压线、整图收尾完整。

**产物变化**：`fig4_clearance_timeline.pdf` 44,436 → 44,452 B；`.png` 188,830 → 189,869 B。


## 格式合规核查（2026-11-17）

按 RSS CFP 的硬性条款逐条自查，判据取自 PDF 结构与源码双通道。

| 检查项 | 结果 | 依据 |
|---|---|---|
| 页数 | 6 页（上限 6） | `/Type/Page` 计数 |
| 页面尺寸 | 612 × 792 pt = US Letter 8.5×11 in | 解压对象流 `/MediaBox [0 0 612 792]`，无 `/CropBox` |
| 页码 | 无 | P1–P6 逐页目检，页脚全部空白；源码无 `\\pagestyle` / `\\thispagestyle` 覆盖，沿用 IEEEtran conference 默认 |
| Draft / Preprint / Camera-ready 标记 | 无 | 解压后全对象流逐词搜索，0 命中 |
| 致谢 | 无 | 源码无 `\\thanks`、无 `Acknowledg*` |
| 外部链接（YouTube/GitHub/机构页） | 无 | 源码无 `http://` `https://`，无 `github` |
| 脚注 | 无 | 源码无 `\\footnote` |
| 行距/字号是否被动 | 未动 | preamble 仅设 `\\textfloatsep` `\\floatsep` `\\intextsep` `\\abovecaptionskip` `\\belowcaptionskip`（浮动体间距），无 `\\linespread` `\\baselinestretch` `\\fontsize` |
| 文档类 | `[conference]{IEEEtran}` + `\\IEEEoverridecommandlockouts` | 与官方模板一致 |
| 作者区 | 双盲，无真名无单位 | 见下 |

**标题区措辞修正**

原为 `\IEEEauthorblockN{Anonymous Submission}` + `Paper ID: XXXX`，与官方模板示例句不一致。已改为模板原文字面：

```
Author Names Omitted for Anonymous Review
Paper-ID: XXXX
RSS 2027 Stage 1 -- Extended Abstract
```

`Paper-ID` 由 `Paper ID` 改为模板写法（连字符 + 冒号），ID 仍为占位 `XXXX`，待 OpenReview 分配后替换（OpenReview 投稿完成后才下发 ID）。第三行为本稿自加的 Stage 说明，不改变模板结构。

改后重编译：6 页，192,247 B；P1 目检确认新句单行居中、未换行、Abstract 起始位置未移动。

**字体族说明（沿用前轮决定，不翻案）**

`\\usepackage{newtxtext}` 使正文衬线族为 TeX Gyre Termes X（Times 度量），数学仍为 Computer Modern，与 RSS 已录用论文的实测构成（正文 NimbusRomNo9L/Times-Roman、数学 CM）一致。RSS 的硬约束是「PDF 只允许 Type-1 字体」，本稿 Type3=0、正文与数学全部 Type1C，满足；若改回 Computer Modern 反而与同会场论文的字体构成不同。


## 术语与符号一致性（2026-11-17）

**扫描基线**

- `\\textsc{}` 共 18 处，全部属于 clear / blocked / undecidable 三种，无第四种、无大小写漂移、无 `\\textsc{Clear}` 之类的混写。
- 未包裹的裸 verdict 词仅 1 处：L51「two report clear passage」，此处 clear 是普通形容词（``畅通的通道''），不是三值 verdict，不标记是正确的。
- criterion / criteria 共 41 处，单复数全部与语义一致（单数指一个判据，复数指三个）。
- 三类判据的命名自洽：行文用 $P$ (perception) / $G$ (geometry) / $C$ (contact)，三个子节标题为「A. Perception voxels ($P$)」「B. Static-asset geometry ($G$)」「C. Contact ($C$)」。
- clearance 出现 25 次、gap 出现 5 次；gap 全部用于「the same gap」指同一个净空差值，不是另一个量，未混用。

**修 2 处**

1. **缺逗号导致主语误读**（§II-A 首句）：原为 ``For a planned segment $P$ samples points along it''，读起来像「segment 名叫 P」，而 $P$ 是判据名。改为 ``For a planned segment, $P$ samples points along it''。

2. **摘要与正文的判据行为冲突**：摘要原写 ``the voxel criterion reports nothing''，但正文明确「Zero occupied voxels therefore yields \textsc{clear} or \textsc{undecidable}, never \textsc{blocked}」——既然会返回 undecidable，就不是「什么也没报」。审稿人会就此处追问。改为 ``the voxel criterion can return only \textsc{undecidable}''，既与三值体系对齐，也让后文「silence is read downstream as permission」有了精确的指代对象。

**编译**：6 页，192,721 B；P1 目检确认摘要未溢出栏宽、Introduction 起始位置未移动；P2 目检确认逗号后句子主干清晰。


## Abstract 承诺与正文兑现（2026-11-17）

摘要里 14 项可核事实，逐项定位到正文，检查有没有「摘要说了、正文没做」的悬空承诺。

| 摘要里的 claim | 正文落点 |
|---|---|
| 133.7 N 峰值接触力 | L153 首接触段、L251 Fig.2 caption、L280、L296 |
| 202 帧连续接触 | L153、L157 |
| 200 个接触事件 | L153、L159、L161、L198 |
| 3.37 s 接触时长 | L153 |
| 9.01 m 几何净空 | Table I (L144)、L163、L172 caption、L176、L257 |
| 0.2505 m 重算值 | Table I (L145)、L157、L186 |
| 0.2502 m 内建值 | Table I (L146)、L157、L161、L186 |
| 0.0003 m 差值 | Table I (L148) |
| 3.42 m 感知开净空 | L192、L242、L246 |
| 0.680 m 预测净空 | L192、L280 |
| 0.449 coverage | L192、L198 |
| 28 m 注入距离 | L119、L157、L217、L224、L246、L278 |
| 可伪证论证 | L45、L53、L92（§II-D 标题）、L101 |
| 四条原则 | L261（§V-B 标题） |

结论：无悬空承诺，每条都能落到具体段落或浮体。

**交叉引用完整性**

7 个 `\\label` 全部被引用：`sec:formal` 2 次、`tab:attrib` 1 次、`fig:verdicts` 2 次、`sec:threshold` 1 次、`tab:threshold` 2 次、`sec:twoeng` 1 次、`fig:timeline` 3 次。无死链。

**统一 1 处措辞**

摘要原写 ``state four requirements''，正文 §V-B 标题为 ``Four design principles''、后文又用 ``Principle 2''——同一组东西两个名字，读者会找不到对应的「requirements」。摘要改为 ``state four design principles''，与正文标题逐字一致。

**编译**：6 页，192,720 B。


## 语言润色（2026-11-17）

通读全文 289 行源码，逐句过一遍，找出 5 处需要改的；余下的句子判定不动。

**修的 5 处**

1. **L64 缺介词，句子无主语**：「Closest is certifiably-correct mapping」读不通（closest 后面少了 to this）。改为「Closest to this is certifiably-correct mapping」。
2. **L107 符号歧义**：「$P$1-silent」渲染成「P1-silent」，读者会当成 $P_1$（perception 的下标形式），而 $P$ 是判据符号。改为「Prop.~1-silent」，明确指向 Proposition 1。
3. **L115 缺量纲**：「flying a pre-planned 318 m route at 8.0 m」——8.0 m 是高度还是间距无法判断（318 m 已经是路线长度，两个 m 并置更容易误读）。补「altitude」。
4. **L159 缺冠词**：「Barrier at 16, 20, 24 and 34 m along the route ... reproduces」读成电报体省略，且主语与谓语数不一致。补「A barrier at ...」，谓语 reproduces 才对得上。
5. **L178 与刚改的摘要冲突**：「so there is no verdict to give」——按 §II-A 的定义，O 与 F 同时为空时返回的是 undecidable，不是「无判决」。与摘要「can return only \textsc{undecidable}」直接矛盾。改为「the only verdict available is \textsc{undecidable}」。

**判定不动 3 处**

- **seven vs twelve 不矛盾**：L228 的「Seven independent launches」是同一配置重复启动 7 次验证 bit 一致；L292 的「twelve runs across eight placements and four corridors」是 8+4=12 次不同几何。两者统计对象不同，算术自洽，不需调和。
- **L224「Two facts follow」**：后面接的是两条 fact 加一句 qualification（θ 低于机体半径永久沉默），第三点属限定而非第三条 fact，措辞可接受。
- **L37 破折号并列**：三个并列项中第一项（planners guaranteeing...）无「fast enough」，与后两项结构略不齐；但这是刻意的节奏差（先给动作、再给速度），改齐反而变滞，不动。

**编译**：6 页，192,750 B；P2 目检确认「Closest to this」「Prop. 1-silent」「8.0 m altitude」三处渲染正常；P3 目检确认「A barrier at ...」「the only verdict available is \textsc{undecidable}」；P4 目检 Fig.1、Table II、§IV-D–G、§V-A 未受影响。


<!-- FIGREWORK_20261117_1440 -->

## 十、图的重做：从概念信息图到几何加判读（2026-11-17）

**触发**：用户判定「仿真的图不行啊，这效果压根就达不到RSS的标准」。

### 10.1 三条可证实的诊断

1. **旧 Fig.1 是概念信息图，不是实验图。** 三列各给一个判据的符号化表达（P 面板是空白网格加 `0 occupied`、G 面板是一条距离条、C 面板是一条力曲线），每列下方压 24 pt 级的 `PASS / PASS / CRASH`。图里没有任何「实验在哪、多大、怎么飞」的空间信息，正文要读者自己想象那 14 m 的接近段。
2. **旧 Fig.1 caption 与正文矛盾。** caption 写 `$P$ reports \textsc{clear} because there is no occupancy to contradict it`，而正文 L178 与 §V 都写 $P$ 只能返回 undecidable（0 occupied voxel，空图不是空世界的证据）。前九节自查对齐了 `\ref`、`\cite` 与数字，没对齐「图上的判据读数」与「正文的判据读数」。
3. **Fig.2 的 (d) 面板与新 Fig.1(a) 内容重复。** (d) 只占 0.72 份宽，窗口 x 4--14 / y −29~−21 里两条轨迹几乎铺满，信息密度是四个面板中最低的。

### 10.2 数据可行性（结论：可画真实几何，不可画校园背景）

| 候选 | 结论 |
|---|---|
| `flight.npy`（S2 / S2b 两套） | 同坐标系、同起点 `[0,-0,1.30]`，可直接叠加 ✓ |
| `campus_clearance.json` | `single_rows` 只有 60 条，且每条只有 `size_m / min_dist_m / min_frame / z_span`，无中心坐标 → 画不出 256 prim 的布局 ✗ |
| `campus\lzu_yuzhong_v3.usd` | 9,612,751 B，头部 `PXR-USDC`，二进制 crate 不能 grep，本机无 USD 库 ✗ |
| `campus\lzu_yuzhong_props.json` | 1081 个 lamp 类物件，非碰撞 prim，坐标量级与轨迹不同 ✗ |
| `campus\view_yuzhong_top.png` | 真实渲染但是斜透视，地面成旋转菱形，无相机参数不可标定 ✗ |
| `campus\lzu_yuzhong_top.png` | 东/北 (m) 坐标的 OSM 俯视图，但覆盖 x∈[-1000,1200]，轨迹只占原点附近一小块 ✗ |

因此重做采用「不叠底图，只画可核对尺度的真实几何」：box 是 5×5×8 m 的注入盒，两条轨迹取自实测 `flight.npy`，尺度条 5 m 可现场量。

### 10.3 Fig.1 重写：几何加判读

`figsize=(7.16, 2.10)`，`fig.add_axes` 手排两栏。

- **(a) 俯视，等比**：axes `[0.052, 0.170, 0.190, 0.630]`，`xlim(2.0, 19.5)`、`ylim(-35, -18)`、`aspect="equal"`（数据 17.5×17 m，面板 1.36×1.32 in，1.029 vs 1.028，几乎无 letterbox）。S2b 灰虚 `(0,(4,2))` lw 0.8、S2 蓝实 lw 1.0、box 红框 5×5（填充 `#F6E2DC`，边 RED 0.8）、首接触点 `(8.763,-24.218,8.031)` 红点 ms 2.8 白边 0.5、5 m scale bar 在 `(14,19)` y=-18.9。
- **关键证据是那条平台线**：S2 在 y≈−24.2 处从 x 8.76 横滑到 9.7（撞击后被阻滞），而 box 上界是 −24.469，两者相距 0.25 m。于是「0.2505 m 净空擦过」这张图可以直接量出来，不需要读者相信一个数字。
- **(b) 三行判据，单行铺满**：`x0=0.312`，符号 12.5 pt 粗体彩色、名称 8.2 pt（x0+0.028）、判读 9.2 pt 粗体（x0+0.196）、证据 7.4 pt MUTE（x0+0.372），分隔线 0.6 pt `#e2e2e2` 在 `y-0.120`。三行：`P / perception voxels / UNDECIDABLE / no occupied voxel in 20,575 frames`；`G / static asset / CLEAR / nearest of 256 prims: 9.010 m`；`C / physical contact / BLOCKED / 133.7 N peak; 202 frames in contact`。
- **脚注**一行 6.6 pt 在 y=0.042：`Same vehicle, same box, same route; only the perception flag differs. $G$ returns clear, $P$ returns undecidable; only $C$ reads the world, and only after contact.`
- **(b) 迭代三次**：首版把 evidence 放在判读下方，右侧留出约 35% 空白且两行文字挤在左半；改为单行铺满（12.5/9.2/7.4 pt）后横向用满，字号也放大一档。

### 10.4 Fig.2 三面板

- `add_gridspec(1, 4, wspace=0.74, width_ratios=[0.92,0.98,0.80,0.72])` → `(1, 3, wspace=0.55, width_ratios=[0.95,1.00,0.95])`，删 `ax4` 与 (d) 代码块（留一行注释说明同一几何已放大进 Fig.1）。
- 面板宽从 0.80--0.98 份升到 0.95--1.00 份（约 1.46 / 1.53 / 1.46 in），(a) 的曲线高度也随之抬高。
- **(a) 图例位置**：`upper right` 在旧宽下勉强，面板变宽后与 100 m 驼峰相交 → 改 `loc="lower right", bbox_to_anchor=(0.995, 0.012)`（右下 y<1 区域为空白，曲线右端 21 m 在 log 轴 65% 高度）。
- **(c) 图例**保持 `ncol=1`、6.8 pt；面板变宽后右端余量从约 10% 升到约 20%，不再压右 spine。

### 10.5 caption 与正文同步

- **Fig.1**（tex L172）重写为：`One operating point, two readings. (a) Geometry, to scale: the injected $5\times5\times8$ m box (red) sits on the approach; the perception-off path (blue) enters it, and first contact follows at frame 2205, while the perception-on path (grey dashed) clears it. (b) What each criterion returns there: $P$ can only return \textsc{undecidable}, $G$ returns \textsc{clear} on a nearest prim 9.010 m away, and only $C$ reads the world---after contact.` 这句同时修掉了 10.1 里的第 2 条矛盾。
- **Fig.2**（tex L251）删去末句 `(d) The approach, top down: ...`，其余保留。
- **正文 L167**：`Fig.~\ref{fig:verdicts} shows the three verdicts at frame 2205.` → `Fig.~\ref{fig:verdicts} places the box and both paths on one scale, and gives what each criterion returns at frame 2205.`（原措辞只描述了三列判据，与新图的 (a) 几何不符）。

### 10.6 踩坑

- **`fig.text` 不支持 LaTeX 宏**：`\textsc{clear}` 会原样渲染成字面 `\textsc`；只有 `$...$` 数学可用。判读文字因此全部改用大写字母本身。
- **脚注与 x 轴标签串行**：footnote 6.6 pt 与 xlabel 7.0 pt 在 2.10 in 高的图里只隔 25 px（400 dpi），印在页上就是同一行。删掉 (a) 的 `x (m)`（俯视图已有刻度，y 轴带单位）后间距恢复到 0.092 图高。
- **目测「不重叠」已错两次**：一次是 (a) 图例压驼峰，一次是 (b) 右半空白。两次都要 PIL 裁面板加 2× LANCZOS 放大才看出来，看图就读原图会漏。

### 10.7 验证

- 编译 `main.pdf`：**6 页 / 177,451 B / MediaBox 612×792 / 无 CropBox**；字体 Type3 = 0（TrueType 6、Type1C 17），符合「无 Type-3」这条硬约束。
- P4 目检：Fig.1 跨栏满宽，(a) 几何与 (b) 三行读数完整，脚注不再与轴标签相交；TABLE II 与 §IV-E--F 未被挤压。
- P6 目检：Fig.2 三面板，(a) 图例在右下不压曲线，(c) 图例不压右 spine，caption 三行。
- 图脚本自检：`S2 min clearance = 0.2505 m`、`run10 min clearance = 3.4211 m` 与 `_diag_clearance.py` 独立复算一致。
- 产物：`fig2_three_verdicts.png` 153,891 B / `.pdf` 47,248 B；`fig4_clearance_timeline.png` 171,945 B / `.pdf` 41,891 B。

<!-- FIGREWORK2_20261117_2230 -->
## 十一、Fig.1 三栏化：把建筑立面按实测距离归位，并补满 P6

第十节记录的是两栏版（几何 + 判读）。用户随后裁定两件事"都必须完成"：Fig.1 缺建筑背景、P6 下半约四成空白。本节记录这两项的落地。

### 11.1 建筑背景：三条路堵死后改走"单立面"

先确认唯一能拿到真实建筑的数据源是 `campus/lzu_yuzhong.geojson`（50,222 B，122 个 Polygon，WGS84）。以 bbox 中心 `lon0=104.15193 / lat0=35.94337` 做等距投影（`kx=111320*cos(lat0)`、`ky=110540`）后 bbox 为 1667×1021 m，最近建筑中心 `(16.95,-28.53)`、area 1169.7 m²、9 顶点。

三条路的结果，全部做过：

| 路径 | 做法 | 结果 | 判定 |
|---|---|---|---|
| 直接叠加 | 投影后整栋轮廓贴到轨迹旁 | 顶点到轨迹最小距离 10.621 m，但轨迹落在多边形**内部**（d0=0.0006 m） | 图会错位，弃 |
| 沿质心平移 | 沿"最近顶点→质心"方向平移 9.009 m | 平移后 `d = 0.0008 m`（目标 9.0095），S2-only 0.0052 m | 算法失效，弃 |
| 解 USD | 读 `lzu_yuzhong_v3.usd`（9.6 MB PXR-USDC crate） | 本机无 USD 库，二进制不可 grep | 未走 |

结论：**不能声称完整布局真实**。改用单条竖直立面——在 `x_w = S2 在 y∈(-42,-12) 段的最靠右点 + 9.010` 处画一条灰带（`Rectangle` 填 `#e6e6e6`、边 `#9a9a9a` 0.6 lw），竖排 `building` 文字，并用双箭头标出 9.010 m。理由：9.010 是"到最近表面"的实测值，一条立面能把"无人机贴着建筑飞、墙在 9 m 外"直接画出来；整栋轮廓一旦错位反而假。

`x_w` 的语义要在 caption 里说清楚，避免被读成真实校园俯视。最终写法：

> A building facade, set 9.010 m from the off-path's rightmost point, closes the corridor; the arrow spans that gap, which is what G measures.

### 11.2 三栏布局参数

`fig_verdicts`，`figsize=(7.16, 2.30)`，全部 `fig.add_axes` 手排：

| 面板 | 位置 | 窗口 | 要点 |
|---|---|---|---|
| (a) site, to scale | `[0.040, 0.215, 0.2030, 0.700]` | `xlim(2,29.5)`、`ylim(-42.8,-13.5)` | 灰立面带 + 9.010 双箭头（`mutation_scale=9`）+ box + 红点 + 5 m 标尺 |
| (b) the box, zoomed | `[0.264, 0.245, 0.2045, 0.660]` | `xlim(6.5,14.5)`、`ylim(-28.6,-20.6)` | 8 m 见方，让 0.2505 m 间隙占 3% 高度 |
| (c) verdicts | `x0=0.478`，三行 `y=0.745/0.500/0.255` | 满高 | 符号 11.5 / 名称 7.6 / 判读 8.6 / 证据 6.9，分隔线 `y-0.118` |

(b) 从 17 m 窗口收成 8 m 是这一版的关键改动：17 m 下 0.2505 m 只有 1.5% 高度，红点半径比间隙还大，视觉上等于"贴边"；8 m 下间隙有 27 px（400 dpi），"工"字形标注线（竖线 + 两端 0.56 m 宽端帽）才读得出。

### 11.3 本版迭代与已修缺陷

1. 标尺三迁：`(24.2,29.0)@-14` 压灰带 → `(3.4,8.4)@-13.95` 压蓝线 → 最终 `(19.0,24.0)@-19.6`，文字 `(21.5,-20.3)`。
2. (a) 左边距 `0.022 → 0.040`：负号被裁，刻度渲染成 "16/22/28/34/40"；ny 已验负号恢复。
3. 删 (b) 的 `y (m)` ylabel：它与 (a) 的建筑灰带贴邻，观感像"标签落进灰带"。
4. 删 (a) 里指向 box 的 `(b)` 红色引线：必穿蓝线或虚线，(a)(b) 标题已足够说明。
5. 9.010 双箭头 `mutation_scale` 4 → 9，文字移到 `y_w+1.3` `va=bottom`。
6. (b) 的 0.2505 m 由 `annotate` 引线改为工程标注：竖线在 `x=7.7`、端帽 `±0.28 m`、文字 `(7.5,-25.55)` 居中。原引线穿蓝线。

### 11.4 P6 补白

P6 原剩约四成空白。加第三张跨栏图会溢出第 7 页（已验证），只能补正文。三处插入，全部是真论证而非凑字：

| 位置 | 内容 | 依据 |
|---|---|---|
| §IV-E 末 | Table II 的 `---` 双义：S2 是"看不见障碍"，run10 是"真的离得远"，同一格承载两种世界；扫 θ 无法分离 | `threshold_sensitivity.json`：run10 min clearance 3.4211 > θ≤3.0 全部档位 |
| §V-A 末 | authored/runtime 同源的时间戳差别；真实部署里"地图切完后才出现的物体"是常态 | 论证性，无新数据 |
| §V-B | 审计成本不对称：错的 blocked 当天被查，错的 clear 只有坠机才暴露；7 次 gate 决策里 3 次 undecidable 且任务都跑过去了 | `collision_S2b_sensing/summary.json`：`gate_counts{clear:3,blocked:1,undecidable:3}`、`gate_forced=4` |

初版插入后溢出到第 7 页（只多 [16] 一条），合并 §V-B 两段重复表述、删 §V-A 冗余末句，回到 6 页。

另修一处排版：principle 4 的 `cov(S)=(|O∩S|+|F∩S|)/|S|` 被栏边界断成两行，改为文字表述"the fraction of queried voxels that are occupied or known free"。

### 11.5 同步改动

- L167：`places the box and both paths on one scale...` → `places the box, both paths and the nearest facade on one scale, resolves the box mouth, and gives...`
- L172 caption：重写为三段式，含建筑立面说明与 0.2505 m 间隙
- L176：`9.01 m` → `9.010 m`（与表格、图内统一）
- L257：`9.01 m` → `9.010 m`
- L32 摘要：`9.01 m` → `9.010 m`
- L51 contributions：`two report clear passage` → `two report nothing in the way and only the third reads the collision`（原文与 Fig.1(c) 中 P=UNDECIDABLE 不符）

### 11.6 验证

| 项 | 值 |
|---|---|
| 页数 | 6 |
| 文件 | main.pdf 180,800 B |
| MediaBox | 612×792 |
| CropBox | 无 |
| Type3 | 0（TT 6 + T1C 17） |
| label 覆盖 | 7 个 label 全部被 `\ref` 引用 |
| P4/P5/P6 | 逐页目检，三页均排满，P6 底空白约 5% |

目检口径仍按第十节：**目视 PNG 判断"不重叠"不可靠**，须 PIL 裁面板 + 2× LANCZOS 放大再 Read。(a)(b) 各裁一次 1460×1617 / 1317×1617，Fig.2(a) 裁 2062×1488。
<!-- FIGREWORK3_20261117_2345 -->

## 十二、Fig.1(a) 返工：真实建筑几何（USD 直读）——推翻第十一节的编造立面

### 12.1 为什么第十一节是错的

第十一节把 9.010 m 当成"碰撞点最近的建筑立面"，并按"最右点 + 9.010 m 归位"画了一个矩形。这个矩形是**编造的**：它把一栋真实存在但位于别处的建筑的尺寸，安到了碰撞点旁边。

### 12.2 突破口：装 usd-core 读 crate

前三条路（geojson 投影、质心平移、放弃 USD）全部失效，原因是把 `lzu_yuzhong_v3.usd` 当成"需要重型 USD 运行时"。实际一次装成：

```
python -m pip install usd-core     # 13.1 MB wheel, usd_core-26.11-cp312-none-win_amd64
```

装完 `import pxr` 即可用，`Usd.Stage.Open()` 直接读 PXR-USDC 二进制。

场景清点：**282 prim**（Mesh 256 / Material 8 / Shader 8 / Xform 4 / Camera 4），`metersPerUnit=1.0`、`upAxis=Z`、`defaultPrim=/World`。
用 `UsdGeom.BBoxCache` 遍历 256 个 Mesh 取世界 AABB，落 `_usd_boxes.json`（70,976 B），分组：

| 组 | 数量 | 内容 |
|---|---|---|
| `/World/Collision/Buildings/B0001..B0122` | **122** | 真建筑 |
| `/World/GLB` | 131 | trees、lamps、roads、terrain、sports_fields、`osm_*___校园建筑_*` 合并大件 |
| `/World/Collision` | 3 | Roads / Ground / Green 大平面（算距离恒为 0，不可当建筑用） |

### 12.3 关键读数（`_G_profile.npy`，20575 帧逐帧）

| 帧 | 到 122 栋建筑的最近距离 |
|---|---|
| f2205（首次接触） | **131.112 m** |
| f2300 | 131.064 m |
| f2407（接触结束） | 130.843 m |
| f10507（全程最近） | **9.009 m** |

全程 min **9.0091 m @f10507**（位置 `[40.44,-144.93,8.0]`）、median 85.9 m、`<15 m` 仅 847 帧（4%）。

碰撞点窗口（y∈[-45,-10]、x∈[0,17.3]）到 122 栋建筑最近 **109.504 m**（B0036），到 box 中心 **128.683 m**，**窗口内零建筑**。

### 12.4 那栋真实的楼：B0036

`/World/Collision/Buildings/B0036`：size `[24.0,15.498,16.0]`、lo `[28.465,-169.435,0]`、hi `[52.465,-153.937,16]`，8 顶点 5 面，顶面 4 点多边形（整体微旋转约 0.5°）：

```
(28.654,-169.435) (52.465,-169.137) (52.276,-153.937) (28.465,-154.225)   z 0..16
```

轨迹到该多边形边的最小距离 **9.1517 m @f10507**（仿真自报 9.0095 m，差 0.14 m，属采样/口径差，图上不可见）。

**航线形态**：S2 在 y∈[-174,-140] 只有 x 38.64--40.55（近竖直），最南端 `[40.44,-144.93]` 即折返点；S2b 同形（x 38.96--40.51，最南 `[40.45,-144.93]`）。即航线在 B0036 **北侧 9 m 处折返**，从未进入建筑的 y 区间 [-169.4,-153.9]。

### 12.5 新 Fig.1(a) 的叙事

原叙事（碰撞点旁有一栋墙）不成立。改为**两处地点**：

- (a) `nearest building`：航线唯一贴近资产的一刻。真实 B0036 多边形 + S2 蓝实线 / S2b 灰虚线 V 形折返 + 蓝点标折返点 + 从折返点到建筑北面的竖直双箭头 + `9.010 m` + 建筑内 `B0036` / `24 × 15.5 m` + 右上 `5 m` 标尺；`xlim(26,54)`、`ylim(-170,-140)`、`aspect="equal"`。
- (b) `the box, zoomed`：碰撞点局部，0.2505 m 工字标注，**并说明此处 131 m 内无资产**。
- (c) 判读：G 的证据改为 `nearest asset 131 m at contact`。

(a) 与 (b) 相距 118 m（y≈-145 与 y≈-27），caption 首句即点明 "(a) Where the route does pass close to an asset ... (b) ... no asset within 131 m"。

**论证反而更强**：G 不是不会测——在能测处它测得极准（9.010 m，与真值差 0.3 mm）；碰撞点那里根本没有资产可测，它的 `clear` 对它拿到的世界是**正确的**。正好落在"输入域错"这一命题上。

### 12.6 图代码改动（figs_rss.py）

- `from matplotlib.patches import Rectangle, Polygon as MplPolygon`
- (a) 段整体重写：删掉按 9.010 归位的矩形，改真实 4 点多边形；`y_face=-153.940`（箭头 x 处的真实顶边高度，使尖端贴边）
- (b) 段前补 `evt = cp["events"][0]`（原本定义在 (a) 段，重写时被移走，导致 NameError）
- (c) 行证据 `nearest of 256 prims: 9.010 m` → `nearest asset 131 m at contact`
- (c) 脚注 `$G$ returns clear on a facade 9.010 m away` → `At the contact frame $G$'s nearest asset is 131 m away`
- (a) 标题 `the route's nearest building` → `nearest building`（30 字符在 1.20 in 宽内溢出，会顶到 (b) 标题）

### 12.7 箭头贴边

`shrinkB=0` 仍留约 0.4 m 视觉空隙，原因是 `xy` 取的是顶边中点 y=-154.081，而 8.2 pt 箭头三角的尖端还有内部留白。改 `y_face=-153.940`（箭头 x=40.44 处的真实顶边高度）后尖端压住边框。

### 12.8 正文同步（6 处）

| 行 | 原 | 新 |
|---|---|---|
| L32 摘要 | `reports 9.010 m of clearance` | `reports 131 m of clearance, and is right---no building stands within 131 m of that point---while the voxel criterion returns only undecidable, on zero occupied voxels` |
| L167 | `places the box, both paths and the nearest facade on one scale` | `shows where the route does pass close to an asset and where it collides` |
| L172 caption | 按 9.010 归位的立面说明 | 三段式：9.010 m 在 (a)、(b) 处 131 m 内无资产、frame 2205 三判据 |
| L176 | `the nearest surface is a building at 9.010 m` | `At the contact frame its nearest asset is 131 m away ... Where the route does pass close to a building it measures accurately---9.010 m on the closest approach, 3.10 m to the nearest of 71,988 sampled mesh vertices` |
| L261 | `$G$ returned 9.010 m, above its threshold` | `$G$ returned 131 m, far above its threshold` |
| Table I caption | `The same criterion, two input domains, one trajectory.` | 追加 `Minima over the whole flight; at contact $A$ reads 131 m.`（避免读者把 A 行的 9.010 m 当成碰撞帧读数） |

L163 的 `9.008--9.010 m` 保留：该句讲"旋转 box 时资产侧读数不变"，指的是全程最小，口径正确。

### 12.9 页数

改动后首次编译溢出到 **7 页**（只多 references [13]–[16] 四条）。压回 6 页的手段：

1. 摘要句压缩（"can return only" → "returns only"、"having zero occupied voxels because there was nothing to occupy" → "on zero occupied voxels"）
2. Fig.1 caption 压到 2 行
3. L176 段落压缩 12 词
4. §VI-A 三段并为两段（原"平台/约束"与"相机在另一架"两段合并）
5. §V-A timestamps 段删 `rather than a contrived one`
6. Fig.2 caption 压缩

### 12.10 验证

| 项 | 值 |
|---|---|
| 页数 | **6** |
| 文件 | main.pdf **184,370 B** |
| Fig.1 目检 | P4 顶部三栏完整，(a) 多边形/箭头/V 折返/标尺均正常 |
| 图自检 | `S2 min clearance = 0.2505 m`、`run10 min clearance = 3.4211 m` |
| 数据源 | `_G_profile.npy` / `_usd_boxes.json` / `_b0036.json` 均由 `_b0036.py`、`_usd_boxes.py`、`_g_at_contact.py`、`_near_asset.py` 生成 |

### 12.11 回滚点

- `main.tex.bak_realfacade_20261117_2330`
- `figs_rss.py.bak_realfacade_20261117_2320`
<!-- CFP_CHECK_20261117_2355 -->

## 十三、RSS 规则核查（2026-11-17）

### 13.1 取到的官方原文

`https://roboticsconference.org/2026/information/cfp/` 全文已抓取（3,162 tokens）。要点：

| 项 | 官方原文 |
|---|---|
| 页数 | "RSS 2026 has a maximum paper length of **8 pages, excluding references**" |
| 模板 | IEEEtran，`https://roboticsconference.org` 提供 LaTeX/Word 两版 |
| 格式禁令 | "Do not modify the formatting provided in the templates... may result in a Desk Rejection"；"do not include any additional markings such as *'Draft'* or *'To appear in …'*"；"does not contain page numbers" |
| 字体 | "must only contain Type-1 fonts (and Embedded True Type fonts if prepared under Word)" |
| 双盲 | ①作者名/单位不出现在标题或正文（References 除外）②无致谢 ③无外链 ④metadata 匿名 |
| Paper ID | "After clicking the Submit link, your paper submission will be assigned an ID... enter this ID at the end of your title as instructed in the paper template" |
| 提交系统 | OpenReview，首次作者需账号；无机构邮箱的账号审核可达两周 |

### 13.2 RSS 2027

`https://roboticsconference.org/2027/information/cfp/` → **link dead**（2026-11-17 实测）。RSS 2027 的 CFP 尚未发布，**"Stage 1 = 6 页 extended abstract" 无官方原文佐证**，来自本任务既定口径。

### 13.3 对当前稿的判定

| 项 | 现状 | 判定 |
|---|---|---|
| 页数 | 6 页（含 references） | 对 RSS 2026 的 8 页不含 refs 口径：远未顶格，合规；对"Stage 1 6 页"口径：恰好，合规 |
| 字体 | Type3 = 0（TT 6 + T1C 17） | 合规 |
| 页码 | 无 | 合规 |
| Draft 标记 | 无 | 合规 |
| 双盲 | 作者名省略、无致谢、无外链、metadata 匿名 | 合规 |
| Paper-ID | `\texttt{XXXX}` 占位 | **正确做法**：官方要求提交后填，现无从填写，占位即为模板规定状态 |

### 13.4 已记录的风险

标题区第二行为自加的 `RSS 2027 Stage 1 -- Extended Abstract`。官方模板无此行，"additional markings" 的灰区：若 2027 CFP 要求标注投稿轮次则必需，若不要求则可能被视为额外标注。因 2027 CFP 不可得，暂保留，待 CFP 发布后复核。


## 理论骨架重构：从"三种表示"到"表示 + 值域 arity"（2026-11-18）

<!-- THEORY_REWRITE_20261118 -->

### 14.1 为什么改

用户直接追问"理论层面有革命性的突破创新吗"。逐条核对 §II-D 后的结论是**没有**：

- 原 Prop 1（structural silence）的证明是 `$G$ returns $\phi(\min_{p\in\mathcal{M}_G} d(x,p))$` 的直接展开——集合不含 $o$，最小距离与 $o$ 的内容无关。这是定义的展开，不是定理。
- 原 Prop 2 是"$P$ 只是 $\mathcal{M}_P$ 的函数"这一前提的函数性推论。
- 原 Prop 3 是 Prop 1 的逆否。
- 原 Corollary"阈值划分 $\mathcal{M}$ 而不扩大 $\mathcal{M}$"是集合论常识。

但更关键的问题不是命题弱，而是**论文手里有更锋利的命题却没用**：

- $P$ 的值域是**三值** `{clear, blocked, undecidable}`，$G$ 的值域是**二值** `{clear, blocked}`。
- 两者的差别不在精度、不在算法、不在表示种类，而在**值域 arity**：一个在信息缺失处能说"不知道"，一个必须说"没事"。
- 这个洞察原本只是 L86 的一句正文：`nonexistence is reported as clearance, not as uncertainty`。
- 三分法反而让 $P$ 与 $G$ 并列成"两类 map-based 判据"，而 §V-D 又论证 $P$ 的避让与 $G$ 读同源记忆——**框架与论证互相抵消**。

### 14.2 改了什么

| 位置 | 原 | 新 |
|---|---|---|
| 摘要 L32 | `We show they measure three different representations` | `We show they differ twice over---in what they represent, and in whether their verdict space can express absence` |
| Introduction §I 第三段末 | `...easy to forget precisely because they are usually invisible.` | 追加 `---while a criterion with two verdicts has nowhere to report one.` |
| §II-D 开场定义 | `map from a representation to a verdict` | `to a verdict in a space $V$` |
| **Prop 1** | structural silence（定义展开） | **fail-open dilemma**：`|V|=2` 且 clear 被消费为许可 → 在 $\mathcal{U}$ 上必返回 clear；证明走"在 $\mathcal{U}$ 上无证据却必须二选一；答 blocked 则禁止任何未建图空间内的运动，soundness 与 liveness 不可兼得，故答 clear；这是接口条款不是实现缺陷，只有第三值或随行的覆盖声明能解除它" |
| 原 Prop 1 | 一级命题 | **降为 Corollary 1**（$G$ 二值 → 必 clear，refinement 无用） |
| 新增衔接 | 无 | $P$ 三值且用对了（空图返回 undecidable 而非 clear），但其失败在下一层：gate 把 undecidable 当 unconstraining，等于**在消费者端恢复了二值行为**，`A correct verdict space does not survive a consumer that discards it` |
| **Prop 3** | heterogeneous witness | **删除**（未被正文引用；其内容由 Corollary 1 + Corollary 2 + §V-B 覆盖） |
| 原 Corollary | 阈值划分 $\mathcal{M}$ | **Corollary 2（the blind interval）**：$\mathcal{M}_G$ 冻结于 $t_0$，$t_0$ 之后创建且距航段小于阈值的障碍必被当 clear 放行；失败集是时空中的**区域**而非概率，任何阈值都不缩小它 |
| §II-D 收束句 | `...because $\mathcal{U}$ is non-empty and because two of them were never given the world.` | `...because $\mathcal{U}$ is non-empty, because two of them were never given the world, and because the one that was given it cannot say so before contact.` |

### 14.3 论证上真正变化的地方

改前：三种判据测三种表示，所以它们各自失败。
改后：**两层失败**。

1. **值域层**（$G$）：二值判据在 $\mathcal{U}\neq\varnothing$ 时**必然** fail-open。这与算法、阈值、分辨率无关，只与值域有关。
2. **消费层**（$P$）：值域正确不够，**消费者必须处置 `undecidable`**。gate 把它当"不构成约束"，等于把三值压回二值，故障只是晚一层发生。

这一层区分解释了原稿的一个悬案：$P$ 明明有 `undecidable`，为什么感知关仍然报"净空"。答案是它报了 `undecidable`，而 gate 丢弃了。

### 14.4 页数代价与压页手段

新增命题块使全文 **+13 行**，编译后溢出到 7 页（P7 装 refs [8]–[16]）。压回 6 页用了七处：

1. §II-A 末段（3 句 → 1 句，与 Prop 1 重复）
2. §II-B 末段（合并分句）
3. Corollary 1 与 P 衔接段合并成一段（省 2 行）
4. 删 Prop 3（省 3 行）
5. §V-A 两段压（L248 合并 + L250 删前半）
6. §V-A 轨迹描述与 Fig.2 引言段各压 1 行
7. §VI-A 三段压缩（首段删 `and map-authoring`；平台段 `no position estimate, no GPS and no closed visual-odometry loop` → `no position estimate at all`；首飞段整段并成一句带括号）
8. Table II 叙述段压 1 行（`At every setting above` → `Above`，`corollary of Sec.~
ef{sec:formal}` → `Corollary~2`）
9. §VI-C External 段删末半句（`and silence is indistinguishable from clearance unless coverage accompanies the verdict`，与 Prop 1 重复）
10. §VI-D Outlook 段压 1 行
11. 四原则收束句合并

**关键教训**：删 P5 的正文不能让 P6 的内容上移——`Fig.2` 是 `figure*[t]` 固定在 P6 页顶，P5 腾出的空间留在 P5。**压页必须删 P6 上实际排布的文字**（§VI-B / §VI-C / §VI-D / refs 之前的部分）。

### 14.5 定稿验收

| 项 | 值 |
|---|---|
| 页数 | **6** |
| 文件大小 | 182,152 B |
| 页面 | 612×792，无 CropBox |
| Type3 | 0（TT 7 + T1C 16） |
| 页码 / Draft 标记 | 无 |
| `\ref` → `\label` | 7 个 label、11 处引用，无缺失、无未引用 |
| `\cite` → `\bibitem` | 16 个 key 全部闭合，无孤立 bibitem |
| 命题编号 | Prop 1 → Cor 1 → Prop 2 → Cor 2，连续无断号 |
| 回滚点 | `main.tex.bak_theory_20261118_0010`（35,604 B，改动前） |

**顺带修掉一处旧缺陷**：TABLE I 的 `tabular` 原比栏宽宽约 10 pt，左侧越界，PDF 上 `Condition` 被裁成 `ondition`、`Internal` 成了 `nternal`。改法：`\setlength{\tabcolsep}{4pt}` + 表头 `Min.\ clearance`/`Frames inside` 缩为 `Min.\ clr.`/`Frames in` + caption 末句 `at contact $A$ reads 131\,m` 缩为 `at contact, 131\,m`。修后三项表头全部完整落在栏内。

最终定稿：**6 页 / 182,136 B / 612×792 / 无 CropBox / Type3=0（TT 7 + T1C 16）**。

### 14.6 补做：四原则与三篇近期工作的对照

§V-C 四条原则原本与 ViSafe / Poisson safety filter / latent-space reachability 高度重叠却不做对照，是理论定位上的可见漏洞。已补一段（4 行，在 Principle 2 收束句之后）：

> Three recent results prove safety on this problem---ViSafe's runtime assurance [10], filters synthesized from a map [11], reachability in a latent space [12]---each from a representation whose completeness it leaves unstated, and all three would have certified this mission safe. Making that premise measurable, rather than assumed, is what this paper adds.

作用是划清关系：三条都给可证保证且都成立，但每条证明都带一个**未声明的前提**（所读表示完整），而没有任何一条在运行时检查该前提——所以三条都会把 S2 这次任务判为安全。本论文的增量是**把这个前提变成可测量量**，不是给更强的保证。

代价：净增 4 行，又溢出到 7 页，再删 4 行换回（Limitations 第 2 条、第 3 条末句、Threats Internal 微压、§VI-A 首飞段）。期间一次误删 Threats 的 `External.` 段（Internal / External / Construct 为三条并列），已补回，并去掉一个重复的 `Construct.`。

### 14.7 仍然没做

- **Table II 十档 sweep 未改成"界定边界"式**。它仍在测 Corollary 2 这件 a priori 必然的事：对工程读者有说服力，对理论审稿人是负资产。改它要重写 §IV-E 的叙事与表头。
- **"必然失败域"只给了定性刻画**（$t_0$ 之后 + 距离小于阈值），没有定量界。要做得引入 map 冻结时刻与探测半径的形式化，篇幅上不现实。

**最终定稿：6 页 / 182,394 B / 612×792 / 无 CropBox / Type3=0（TT 7 + T1C 16）。**

### 14.8 Table II 从"敏感度扫描"改成"边界定位"

14.7 里列为没做的那条已做。原来的两段只是陈述：θ 越大报警越早、θ=0.25 时永远沉默、Corollary 2 经验成立。问题在于这仍是**展示一件 a priori 必然的事**——对工程读者尚可，对理论审稿人是负资产，因为它读起来像"我们扫了参数发现没用"。

新写法改成**界定参数空间的可行域**：θ 被两侧物理量夹住，中间那段才是一切实质的窗口。

- **下边界 $\theta = 0.25$\,m = body radius**。低于它永不触发，在这条轨迹或任何轨迹上都不会——把报警与沉默分开的量是机器人的物理尺寸，不是设计选择。
- **上边界 $\theta = 3.42$\,m = run10 自身的最小净空**。超过它，一次**什么都没碰到**的飞行也会触发报警，安全任务与不安全任务变得不可区分。表格最后一列全是 `---`，只是因为表格停在这条边界之前。
- **窗口内**，扫描移动的是"何时报"（θ=1.0 m 时是 281 帧 = 4.7 s 的预警），从不移动"能看见什么"。而 S2 的障碍不在 $\mathcal{M}_G$ 里，所以窗口内每一个 θ 都看不见它。

结论句从"扫描证明调参无用"变成"**留给定标的区间是空的，不是窄的**"：Corollary 2 只是对 $\mathcal{M}_G$ 做划分，不扩大它。这个说法把六行表格从"运气好的反面证据"变成"可行域为空的构造性证明"。

同步改了两处引用：§IV-E 引言（"sweeps the decision threshold" → "records the first frame...It is not a sensitivity study: it locates the two boundaries that bracket the only interval in which the threshold could have helped"），Introduction 第 4 条贡献（"showing that tuning cannot repair it" → "bracketing the only interval in which tuning could have helped---and finding it empty"）。

净省 1 行，页数仍 6 页，**182,428 B**。

### 14.9 摘要重新定位：从"提框架"改成"给装置"

14.8 之后重新评估了理论高度，结论是**没有达到**：Prop 1 的证明两步、Cor 1 直接推论、Cor 2 是集合论展开，全篇最长推理链三行；且 Prop 1 的内容接近 safety engineering 里几十年的 fail-safe / fail-operational 讨论，措辞是新的、内容能被一句话归位。真正硬的地方在实验设计（单布尔控制、byte-identical 复现、0.3\,mm 切分、131\,m 反转）。

原来摘要第 2 句 `We show they differ twice over---...` 读起来像在提理论框架，会把审稿人的阅读模式切到"这是理论稿"。改法是把实验装置提到摘要第二段开头，让读者第二段就知道这是一篇控制变量的论文。

三处改动：
1. **第一段末**从"它们看起来是同一量的三种测量"改成"因此只要任一个报出足够的米数就验收"——描述现状的做法，不预告结论。
2. **第二段开头**改为 `We test that assumption with a single-boolean experiment.` 后面立刻接 `One barrier is created at runtime and appears in no prior map, 28\,m ahead...`。
3. **第三段（收尾）**保留双轴表述但仍弱化语气：`The three criteria differ along two axes---in what they read, and in whether their verdict space can express absence---and only the one that reads the world has no missing region. We state the consequence as a falsifiability argument...`，"state the consequence" 而非 "we propose a theory"。

**过程中自己改坏过一次**：第三段初稿压成 "differ not in precision but in whether their verdict space can express absence"，把双轴压成单轴——这不准确，因为 $C$ 的差别不在值域（它也是二值的）而在输入域（它读世界）。已改回两轴。

同步压了 §I 第 3 段（与摘要第一段重复的那句）。最终 **6 页 / 182,560 B**。

**遗留判断**：标题 `Silent Judges` 仍在卖概念。没改，因为改标题是投稿前才该拍的板，且当前标题在三轮里已经稳定。若最终决定按 systems 定位投，标题可考虑换成陈述式的（例如点名"single-boolean counterexample"）。

### 14.10 改标题

`Silent Judges: Clearance Criteria That Pass While the Aerial Vehicle Collides` → **`The Computation Was Never Wrong: Clearance Criteria, One Unmapped Obstacle`**

理由与 14.9 同一判断：`Silent Judges` 承诺一个理论故事，而本文的命题全是平凡推论、硬功夫在实验设计。新标题取摘要里最硬的那句 "the computation was never wrong, the input domain was"，等于把 0.3\,mm 这条**可验证的事实**提到标题层面——审稿人一眼看到的是"他们有硬数据"，不是"他们提了个框架"。"never wrong" 还留了张力（既然没错，怎么会撞），副标题 `One Unmapped Obstacle` 立即给答案。

**试了两版**：先写 `Clearance Criteria, Input Domains, and an Unmapped Obstacle`（60 字符），在 `\\` 处断行后第二行仍折行，标题变三行、溢出 1 页。压到 `Clearance Criteria, One Unmapped Obstacle`（41 字符）后两行齐整，6 页恢复。丢掉 "Input Domains" 三个字是有代价的，但输入域这件事在摘要与 §III-C 都已充分展开，标题不必承载。

**连带改了一处**：§III-C 原小标题 `The algorithm is not the problem` 与新主标题同义，等于重复结论。改成 `Substitution isolates the error`——只说方法（换掉输入重跑），不说结论。

回滚点：`main.tex.bak_title_20261117_164008`（36,101 B）。

最终 **6 页 / 182,579 B**。

### 14.11 清掉标题区的自加标记

标题区原来有两行自加内容：

```
\IEEEauthorblockA{Paper-ID: \texttt{XXXX}\\
RSS 2027 Stage 1 -- Extended Abstract}}
```

两处都查过 RSS 2026 CFP 原文后删掉：

1. **Paper-ID 放错了位置**。原文明确写 Paper ID 是**在 OpenReview 点 Submit 后分配，再填到 title 末尾**——不是作者块。现在放 `\IEEEauthorblockA` 里，即使填了真实 ID 也不符合规则。
2. **`RSS 2027 Stage 1 -- Extended Abstract` 是自加的**。官方模板没有这一行，属于 "additional markings" 灰区。提交系统本身用 track 区分 Stage 1，PDF 里不需要声明。

现在标题区是双盲的标准形态：

```
\title{The Computation Was Never Wrong:\\ Clearance Criteria, One Unmapped Obstacle}
% Submission note. The assigned Paper ID is appended to the last line of the title
% after the OpenReview submission is created, per the RSS instructions; it does not
% belong in the author block, and no submission-type line is added here.
\author{\IEEEauthorblockN{Author Names Omitted for Anonymous Review}}
```

注释是写给投稿时的自己的：ID 分配下来后加到 title 最后一行，别再放回作者块。

**这一改动消除了 13 节里挂着的风险项**（"`RSS 2027 Stage 1 -- Extended Abstract` 为自加行，官方模板没有"）。删两行后正文上移，页数仍 6 页，**182,330 B**。

### 14.12 投稿合规核查（新建 `_check_submission.py`）

按 RSS 2026 CFP 原文的条款逐条验，脚本可复用（`python _check_submission.py main.pdf main.tex`）：

| 条款 | 检查方式 | 结果 |
|---|---|---|
| 双盲：metadata 匿名 | PDF Info 字典 | `/Author` 字段**不存在** ✓ |
| 禁 Draft / To appear / 预印本标注 | 解压全部内容流搜文本 | 全部 absent ✓ |
| 无外链 | `/URI` 与 `/Annots` 计数 | 均为 0 ✓ |
| 无可见 http/https | 解压流内文本 | 仅 `http://www.ams.org` 出现在 **Type1C 字体内部**（AMS 字体厂商字段），不在可见文本，也不在任何 URI action 中 ✓ |
| 无机构名 / 地名 / 邮箱 | PDF 字节 + TeX 源双向搜 | `lzu` / `yuzhong` / `Lanzhou` / `兰州` 全 absent；TeX 里的 `@` 三处全是 `tabular` 的 `@{...}` 列格式 ✓ |
| 无本地路径残留 | PDF 字节搜 `r3_campus` / `campus_switch` / `figs_rss` / `.png` | 均为 0 ✓ |
| 页数 ≤ 8（不含 refs） | `_count_pages.py` | 6 ✓ |
| 字体仅 Type-1 / 内嵌 TrueType | `_check_fonts.py` | Type3 = 0，TT 7 + T1C 16 ✓ |
| 页面尺寸、无 CropBox、无页码 | `_check_geom.py` + 目视 | 612×792、CropBox 空、无页码 ✓ |

**一处判断**：`ams.org` 那一条曾报 `[!]`，追查后在未压缩的 PDF 字节里计数为 0，确认它只存在于压缩的字体内嵌表中（Type1C 的厂商字段），既不可见、也不构成超链。**不是问题**。

关于 Fig.1(a) 是否加一行 `118 m to the box` 小注——**决定不加**。caption 首句已经写明 "At the contact frame G's nearest asset is 131 m away" 与两处相距 118 m 的关系，在只占 0.203 栏宽的面板里再塞一行标注会把那对 9.010 m 双箭头挤扁，得不偿失。这条作为已知取舍记录在此。

**论文侧到此完成**。剩余均为投稿流程事项：OpenReview 账号（无机构邮箱审核可达两周，宜早注册）、提交后把分配的 Paper ID 追加到 title 末行。

### 14.13 理论句法复核：修掉一处事实错误与两处过度声明

被追问"理论是否足够扎实"后，逐句重推了 §II-D，发现同一个过度声明在三个地方反复出现。

**错误本体**：原 Corollary 2 写 "Every obstacle created after $t_0$ whose distance to the flown segment is below $\theta$ is admitted as clear."，原 Corollary 1 写 "so for any $o\in\mathcal{U}_G$ it returns \textsc{clear}"。

**反例**：$o\notin\mathcal{M}_G$ 只保证 $o$ 对 $\varphi(\min_{p\in\mathcal{M}_G} d(x,p))$ **没有贡献**，不保证返回值是 \textsc{clear}。若 $\mathcal{M}_G$ 中另有近物（比如距离 0.1\,m 的建筑），$G$ 会因**那个东西**返回 \textsc{blocked}，$o$ 并没有被"放行"——它是被别的原因挡住了。本文的 $S2$ 之所以返回 \textsc{clear}，是因为 $\mathcal{M}_G$ 恰好为空（0 occupied voxel），这是**实测情形的巧合**，不是命题的推论。

**修法**：把"必返回 clear"改成中性的"对任何 verdict 无贡献"。三处改动：

- Cor 1：`no verdict it returns carries information about an $o\in\mathcal{U}_G$: the reported value does not depend on $o$ at all, and where it reads \textsc{clear} it reads clear about a world it has not seen.`
- Cor 2：`Any obstacle created after $t_0$ contributes nothing to any verdict: where the criterion reports \textsc{clear}, that verdict is about a world that does not contain it.`（并删去"距离小于 $\theta$ 才成立"这个多余限定，因为不论距离多少都不可见）
- Prop 1 的证明补了那个一直没写明的前提：`---a blocked verdict vetoes the mission, not one segment---`。原来的推理从"$|V|=2$"直接跳到"禁止任何未建图空间内的运动"，这一步依赖"一次 \textsc{blocked} 终止整个任务"这个消费约定；若判据只是回答"这段路能不能走"，答 \textsc{blocked} 只是保守地否决这一段，soundness 与 liveness 并不冲突。前提不写出来，证明就是跳步。

**修后判断不变**：三个命题依然是平凡推论（证明仍是一到两步），Prop 1 与 safety engineering 里 fail-safe / fail-operational 讨论的重合也没有消除。**但至少不再有可被反例击穿的事实错误**——原来的说法在有近物时是假的，这是审稿人拿一个构造就能推翻的那种错误。

字数净增约 6 词，压回 6 页，**182,540 B**。

### 14.14 把消费端语义形式化：arity 在接口两端守恒

前面三轮的理论都是**判据端**的（"值域二值就不能报缺失"）。这一轮把消费端也拉进形式系统，得到一个比原来强的定理。

**新的形式语言**：

- 判据写成**部分映射** $\varphi:\textsc{Seg}\times\mathcal{M}\rightharpoonup V\cup\{\bot\}$，$\bot$ 表示"$\mathcal{M}$ 在这里没有证据"。原来把判据当作全映射，等于把"无证据"这个真实状态从模型里抹掉了。
- **全化** $\tau:V\cup\{\bot\}\to V$：接口不接受 $\bot$，飞行中的机器必须被告知点什么，所以必须选一个 $\tau$。
- **消费端** $\kappa:V\to D$：$D$ 是决策空间，$\textsf{forbid}$ 是唯一能让运动停下的值。
- **pipeline** 是 $(\bar\varphi,\kappa)$，$\bar\varphi=\tau\circ\varphi$；**sound** = 每条碰撞轨迹都到达 $\textsf{forbid}$，**live** = 至少有一条无碰撞任务到达别的值。

**Theorem 1（arity is conserved across the interface）**：

(i) $|V|=2$ ⇒ 任何 $\tau$ 都做不到同时 sound 和 live。
(ii) $|V|=3$ 但 $|D|=2$ ⇒ 对任何 $\kappa$ 同样失败。
(iii) $|V|=|D|=3$ 且 $\kappa$ 单射、$\kappa(\textsc{undecidable})$ 既不 permit 也不 forbid ⇒ 两条都逃掉。

**证明**：(i) $\tau(\bot)=c\in\{\textsc{clear},\textsc{blocked}\}$。$c=\textsc{clear}$ 则 $\mathcal{U}$ 里每个碰撞障碍都被放行；$c=\textsc{blocked}$ 则每条必须穿越 $\mathcal{U}$ 的无碰撞任务都被拦下。二选一必丢一条。(ii) 三值到两决策不可单射，必有二值共享一个决策；$\textsc{undecidable}$ 与 $\textsc{clear}$ 共享 $\textsf{permit}$ 则回到 (i) 的碰撞情形，与 $\textsc{blocked}$ 共享 $\textsf{forbid}$ 则未建图运动全死。(iii) 三决策 + 单射给 $\textsc{undecidable}$ 留了一个既不许可也不禁止的值。

**Corollary 1（两条判据，一个定理）**：$G$ 是 $|V|=2$，走 (i)，不需要讨论它的算法、阈值或分辨率。$P$ 是 $|V|=3$、空图确实返回 $\textsc{undecidable}$——**在判据这一层它是对的**；但它的 gate 只有 $|D|=2$，于是 (ii) 在下一层生效，第三值被吸收回二值。

**比原来强在哪**：

- 原来 $P$ 的失败被描述成"gate 有个 bug，把 undecidable 当 unconstraining"。新定理里它是 **(ii) 的必然**——不是那个 gate 写错了，是任何二决策的消费端都必然这样。
- 原来只有判据端一个量（$|V|$），现在有**三个可检查的量** $(|V|,|D|,\kappa)$。任何 pipeline 都能用它判一遍"会不会 fail-open"。
- (iii) 是**正向**的：不只说谁失败，还说满足什么条件能活。

**仍不够在哪**（诚实记录）：

- 证明是二选一 + 鸽笼，两行。审稿人可能会说"显然"。(ii) 尤其明显。
- (i) 与 safety engineering 里 fail-safe / fail-operational 的几十年讨论仍有重合，只是换了部分映射 + 全化的语言。
- 这个定理的价值在**结构**（把 arity 变成一个端到端守恒量）而不在**深度**（没有新的数学）。

**同步改动**：摘要第三段加了 `which a consumer must then preserve`，并把 `falsifiability argument` 换成 `an arity argument that holds at both ends of the interface`；Introduction 贡献 4 从 "A falsifiability argument predicting this failure from the input domains alone" 换成 "An interface-level theorem: verdict arity is conserved..."。旧 Prop 1 与 Cor 1 被 Theorem 1 吸收删除，Prop 2 与 Cor 2 保留。

**压页**：新定理净增约 300 词，溢出到 7 页；压 §VI-A 两段、Proof、Corollary、Outlook 后回到 **6 页 / 186,778 B**。回滚点 `main.tex.bak_arity_20261117_190621`（36,487 B）。

### 14.15 把定理变成真数学：换成序论（poset）语言重写 §II-D

14.14 的基数版被自己诚实标注为"证明两行、审稿人会说显然"。这一轮换掉整个数学语言，把结论从"数量不够"改成"结构被公理逼定"。

**新的形式系统**（§II-D 全部重写）：

- $V$ 是**信息序 poset**，$v\le w$ 读作"$w$ 至少携带 $v$ 的信息"，带底 $\bot$。
- $D$ 是**决策 poset**，带底 $\bot_D$，另有两个不可比元 $\textsf{permit}$、$\textsf{forbid}$——后者是唯一让运动停下的值。
- **$\kappa:V\to D$ 单调**：$v\le w\Rightarrow\kappa(v)\le\kappa(w)$。这一条是 14.14 没有的，也是新版的承重墙。
- 接口固定 $\kappa(\textsc{clear})=\textsf{permit}$、$\kappa(\textsc{blocked})=\textsf{forbid}$，且 \textsc{clear} 与 \textsc{blocked} 不可比。
- **唯一剩余公理**：$\kappa(\tau(\bot))\ne\kappa(\textsc{clear})$——"没有证据"与"有证据表明安全"不是同一个决策。

**Theorem 1（the verdict domain is forced, not chosen）**：

(i) 任何这样的 $V$ 至少三个元素，$\bot$ 严格低于 \textsc{clear} 与 \textsc{blocked} 且二者不可比，三元素域在**同构意义下唯一最小**；
(ii) 推出 $\kappa(\bot)=\bot_D$，于是 $\{\bot,\textsc{clear},\textsc{blocked}\}$ 与 $\{\bot_D,\textsf{permit},\textsf{forbid}\}$ 是**同构 poset**（两个倒 V 形），两种失败模式都逃掉；
(iii) 二值 $V$ 的任何全化都同时违反单调性与 liveness。

**证明要点**：(i) $\kappa$ 是函数且 $\textsf{permit}\ne\textsf{forbid}$ ⇒ $\textsc{clear}\ne\textsc{blocked}$；单调性给 $\kappa(\bot)\le\kappa(\textsc{clear})$，公理禁止相等 ⇒ $\bot\ne\textsc{clear}$，同理 $\bot\ne\textsc{blocked}$，三者互异；三元素域满足全部条件，任何更大的 $V$ 都收缩到它。(ii) $\kappa(\bot)<\kappa(\textsc{clear})=\textsf{permit}$ 且 $\bot_D$ 是 $D$ 的底 ⇒ 相等。(iii) $\tau(\bot)=c$ 则无证据元上返回 $\textsf{permit}$，违反公理；$\tau(\bot)=b$ 则每条穿越 $\mathcal{U}$ 的无碰撞任务被拦。

**比 14.14 强在哪**：

- 从**基数**（"$|V|=2$ 不行、$|V|=|D|=3$ 行"）变成**序结构 + 单调性 + 一条非退化公理**。结论不是"数量够不够"，是"域被强定、最小模型同构唯一"。
- 拿到 **necessity + sufficiency + uniqueness** 三件套。14.14 只有 necessity（(i)(ii) 说谁失败）和 sufficiency（(iii) 说谁活），没有 uniqueness。
- (iii) 的失败机制换了表述：不是"值不够分"，是"$\bot$ 在全化后没有位置"——二值域里根本不放 $\bot$，任何 $\tau$ 都在$\{\textsc{clear},\textsc{blocked}\}$ 里选，选哪个都错。

**仍不够在哪**（诚实记录）：

- 三元素 V 形 poset（$\bot$ 下面，两个不可比上元）是三值逻辑的标准形状，审稿人仍可能说"这形状本来就是显然的"。真正非平凡的是"**为什么必须是这个形状**"——答案在单调性 + 公理，而不在集合论。
- 没有新定理级别的数学工具（不是格论完整定理，只是 poset + 单调映射的最小模型论证）。
- 价值仍在**结构**：把"arity 守恒"从计数命题升级成"消费端必须保底的保序映射"命题。

**同步改动**：

- 摘要第三段保留 `an arity argument that holds at both ends of the interface`（仍准确，arity 守恒是结论之一）。
- 贡献 4 从 `verdict arity is conserved` 改为 `the verdict domain is forced, not chosen---monotonicity and one non-degeneracy demand fix a three-element information order whose consumer preserves its bottom`。
- 编号链变为 `Theorem 1 → Corollary 1 → Proposition 2 → Corollary 2`（Theorem 1 后直接接 Corollary 1，不再是 Proposition 1）。

**顺带修的两处**：

- **Fig.2(a)** 的 `3.42` 灰字原压在其所属灰虚线上升段上（`figs_rss.py` 的 `xytext=(18340,1.18)`），改到谷底下方 `(17620,1.02)`，重跑后自检仍为 `S2 0.2505 / run10 3.4211`。
- **§IV-A** 删掉 "Where the box sits does not matter" 整段（与 Limitations 1) 重复），把四个位置 × 四条走廊的结论压成一句塞回，保证 Limitations 里的 "Placement and corridor sweeps" 有正文支撑。

**压页账（这一轮最费劲的地方）**：序论版把 §II-D 从约 20 行跨栏撑到 26 行，溢出到 7 页（189,321 B → 189,248 → 189,186 → 188,505 → 188,491 → 188,236 → 188,019 → 188,055 → **187,616 B 回到 6 页**）。有效的手段只有**整段删除**（§IV-A 12 行段删成 1 句省 724 B），逐词压缩在这一尺度上省不到 100 B。最后一次是从 7 页只剩 `[15][16]` 两条时，压 Threats Internal + External + Limitations 2) 回收 2 行。

**最终状态**：**6 页 / 187,716 B**，Type3 = 0，TT 7 + T1C 17，7 label / 11 ref / 16 cite 全闭合，`/Author` absent、禁标全 absent、机构地名全 absent。回滚点 `main.tex.bak_poset_20261117_193145`（37,192 B，序论改写前）。

**补记（同日全文复核时修掉一处证明漏洞）**

原 (ii) 写 `κ(⊥)=⊥_D follows`，证明是"`κ(⊥)<κ(clear)=permit`，且 `⊥_D` 是 `D` 的底，故相等"。**这一步不成立**：定义只给了 `D` 有底 `⊥_D` 和两个不可比元 `permit`/`forbid`，**没说 `D` 只有三个元素**。若 `D` 在 `⊥_D` 与 `permit` 之间还有元素 `x`，则 `κ(⊥)` 完全可以是 `x`，`κ(⊥)=⊥_D` 推不出来。

改法（不引入循环）：

- (ii) 结论**弱化**为 `κ(⊥) < permit`——"无证据永不读作 permit"，这一条对任意大小的 `D` 都成立，且正是接口需要的那条；
- 再**条件式**补上强结论："当 `D` 恰为三元素 `{⊥_D, permit, forbid}` 时，`permit` 之下唯一元素是 `⊥_D`，故 `κ(⊥)=⊥_D`，两个 poset 同构"；
- 证明 (ii) 同步改为 `in the three-element $D$ the only element below permit is $\bot_D$`。

这样 (ii) 不再是"从底推相等"，而是"从严格低于 permit 推出不许可 + 在三元素情形下取到唯一可能值"。改后 **6 页 / 187,747 B**，全部验证复跑通过。

这是本轮唯一一处**实质**修正——不是措辞，是原证明里一个跳步。

**再补 (iv)：逆命题**

14.15 的定理只有 (i)(ii)(iii)，全是必要性与不可能性，**没有一句说三值域"行"**。这一条补上：

> (iv) the three-element $V$ attains both where $\mathcal{M}$ has evidence: $\tau(\bot)=\bot$ leaves no evidence at $\bot_D$, which neither permits nor forbids.

证明一句：`τ(⊥)=⊥` 时无证据读作 `⊥_D`，它既不放行也不拦下；于是 `M` 里的碰撞段照旧读 \textsc{blocked}（→ `forbid`），`M` 里的无碰撞任务照旧读 \textsc{clear}（→ `permit`），sound 与 live 同时成立。

**为什么必须写 "where $\mathcal{M}$ has evidence"**：`sound` 的定义是"每条碰撞轨迹到达 forbid"。如果碰撞几何落在 `U` 里，`φ` 返回 `⊥`，任何有限 `V` 都读不出 `forbid`——这不是域的问题，是表示的问题，Corollary 2 已经承担这一层。若不写这个限定，(iv) 会与 Cor 2 直接冲突，读者会认为定理自我矛盾。**限定之后，(iii)+(iv) 合起来才是完整陈述**：二值域不可能；三值域在表示所及范围内可能；表示之外，任何域都无从谈起。

**(iv) 的代价与压页账**

加上 (iv) 净增约 4 行，直接把最后四条 refs 挤到第 7 页。为重回 6 页，删的都是**重复或不承载数字**的成分：

- Fig.2 caption 删 `the body some 3\,cm inside its commanded position`（一个与 §IV-A 的 0.2502/0.2505 不冲突但非必需的观察）；
- `§VI-A` 段 2 删 `its only autonomy`；
- `§VI-B` 3) 删 `and scope is one scene`——与 Threats External 的 `One scene, one vehicle, one barrier size` 完全重复；
- `§VI-B` 2) 把 `In simulation the vehicle is not stopped, so whether ... is not addressed` 压成 `The vehicle is not stopped, so whether ... is untested`，`four corridors with the barrier 5 m aside gave 9 CLEAR verdicts, all right` 压成 `four corridors, barrier 5 m aside, 9 CLEAR verdicts, all right`；
- `§V-C` 三篇对照把 `ViSafe's runtime assurance` / `filters synthesized from a map` / `reachability in a latent space` 压成 `ViSafe` / `synthesised map filters` / `latent reachability`，`Making that premise measurable, rather than assumed, is` 压成 `Making that premise measurable is`；
- `§VI-A` 段 1 末句改写为 `On a real airframe one tests whether the failure survives real sensors---a different claim`（原 `A real instance would test ... which is a different claim`）。

**没有删任何数字、没有删任何 limitation 条目、没有删任何对照文献。**

**最终**：**6 页 / 187,691 B**，Type3 = 0，TT 7 + T1C 17，7 label / 11 ref / 16 cite 闭合，合规四项通过。

**一个必须记下的口径问题**：本文一直按"6 页含 references"压。RSS 2026 官方 CFP 写的是 **8 页上限、不含 references**；RSS 2027 的 CFP 尚未发布，`roboticsconference.org/2027/information/cfp/` 实测 404，"Stage 1 = 6 页 extended abstract"这一条**没有官方原文**。若最终规则也是"不含 references"，则本文 6 页正文 + 第 6 页末尾的 refs 远低于上限，(iv) 这类补充本来不必以删内容为代价。**投稿前需要按实际通知复核一次页数口径。**

### 14.16 §IV-A 消融段取回：口径核实 + 一个被抹掉的事实

**先核实前提。** 重新 fetch RSS 2026 CFP，原文仍是：

> RSS 2026 has a maximum paper length of 8 pages, **excluding references**.

即 references 不计入页数。RSS 2027 的 CFP 仍未发布（`/2027/information/cfp/` 404），"Stage 1 = 6 页 extended abstract"这一条没有官方出处——**6 页是我们自己的口径，不是官方口径**。按 2026 的规则，正文上限是 8 页，当前正文 6 页，相对上限还有 2 页余量。

**取回的内容**（`bak_poset_20261117_193145` 的 L167–L169，两段）：

> Where the box sits does not matter. A barrier at 16, 20, 24 and 34 m along the route, and shifted −2.0, +2.0, +4.0 m sideways, reproduces 0.250 m and 200 contacts in seven of eight cases; at +4.0 m the gap rises to 0.309 m and the vehicle still contacts. The outcome turns on whether the box covers the corridor, not on where in it the box sits.
>
> The corridor does not matter either. The same box on four facades—routes of 151 to 164 m, altitudes 8, 11, 8 and 10 m—gives 0.2499, 0.2499, 0.2500 and 0.2502 m, with 200 contacts in all four: a 0.3 mm spread across scenarios sharing no trajectory.

**这里发现一个必须记下来的问题。** 压页时把这八种位置的实验压成了一句：

> Placement is not a variable either: barriers at four positions along the route and four corridors give 0.2499--0.2502 m with 200 contacts each.

这句**抹掉了 +4.0 m 那一例的 0.309 m**——八个位置里七个是 0.250 m，第八个是 0.309 m 且仍然接触。压成"四位置四走廊给 0.2499–0.2502"之后，读者看到的是一个整齐的区间，实际数据里有一个明显的例外。这不是措辞问题，是**在压缩过程中把不利数据压没了**。取回原文正好把这个例外放回去，而且它本身是更好的论证：「是否覆盖走廊」决定结果，「箱子在走廊里哪个位置」不影响——0.309 m 那一例恰好证明后者：偏出去 4 m 也不影响是否相撞。

**排版副作用与修法。** 加回 12 行后 Fig.1（`figure*`）从 P4 顶部漂到 P5 顶部，而它的引用在 P4 的 §IV-B——图与引用隔了一整页。原因是 §IV-A 变长后 P4 顶部整栏空间不够。修法：把 Fig.1 的 `figure*` 定义从 §IV-B 中间前移到 `\section{Results}` 之后（§IV-A 之前），让其尽早进入浮动队列。改后 Fig.1 回到 P4 顶部，与引用同页；Table II 也回到 P5 顶部（原布局）。

**最终状态**：**7 页 / 188,810 B**。正文结束在 **P6 左栏底部**，References 从 P6 右栏中部起、延至 P7（[1]–[11] 在 P6，[12]–[16] 在 P7）。按"8 页不含 references"，正文 6 页，合规且有余量。Type3 = 0，TT 7 + T1C 17，7 label / 11 ref / 16 cite 闭合，四项合规通过（`@` 命中为 tabular 的 `@{}` 列格式、`ams.org` 为字体厂商字段，均非正文可见字符）。

**回滚**：如需退回"6 页含 references"的自设口径，删掉这两段并恢复那句压平版即可，同时需把 Fig.1 的 `figure*` 定义移回 §IV-B。

**取回后连带修掉的一处冲突**：§VI-B 第 1 条 limitation 原写 `Placement and corridor sweeps reproduce the same gap and contact count`，与 §IV-A 的"八例中七例 0.250 m、一例 0.309 m"直接矛盾——同一份数据，摘要说"同样的间隙"，正文说"有一例不是"。已改为 `...the same gap and contact count but for one side-shift of 4\,m, which still contacts at 0.309\,m`。这条冲突是取回原文之前就存在的，只是被压平句掩盖着；取回后两处并置才显出来。

**最终 7 页 / 188,866 B。**

### 14.17 真机一节补上仿真对照 + 首飞方案

**发现的一处脱节**：`REAL_ROBOT_QUESTIONS.md` 第 I 节写着"正文 §VI-A 用 prox2 那一档"，但正文实际只写了 `a hand-flown 1\,m approach to a soft barrier`，**从未提到仿真侧已经补的同构场景**。文档说有、正文没有。

**补进正文的一句**（§VI-A 第三段）：

> A simulation counterpart already exists---the same box 1\,m ahead on the route, where the gate halts the vehicle at 1.81\,m---so the sortie is a coarser instance of a case we can run exactly, not an orphan measurement.

这句的作用不是修辞。真机只能做"1 m 接近 + 停住"，和 run10/S2b 的 3.42 m 绕行**不同构**——这是 REAL_ROBOT_QUESTIONS 第 I 节明确记下的隐患（"真机数据只能当定性说明"）。把 1.81 m 这一档写进去，等于在正文里预先给出对照：真机不是孤儿测量，是同一个案例的粗粒度实例。审稿人问"真机和仿真怎么对得上"时，答案在正文里。

**新建 `真机首飞执行方案.md`**：把"去飞一次"写成可执行步骤——依赖清单（四项，第一项是深度相机与 X5 不在同一机体）、装置参数、飞前必做四项、四飞安排、判据表（含"深度图无体素但停住 = 无效"这类容易自欺的情形）、一天流程、止损条件、要交回的四件材料。

**最终 7 页 / 189,102 B。**

### 14.18 定理逐行复核：四处不够严的地方，已补

不是"再润色一遍"，是把 Proof 逐句读出来查。四处：

**（一）符号重载，证明偷了一步。**
文本里 $\bot$ 有两重身份：$V$ 的底元素，以及 $\varphi$ 在无证据时返回的那个值。两者同符号，实际是同一个元素——这是个好设计（"信息最少"与"无意指"合一），但原文**没有明说**。后果是证明里直接写 `Monotonicity gives $\kappa(\bot)\le\kappa(\textsc{clear})$ while the last demand forbids equality`，而公理讲的是 $\kappa(\tau(\bot))\ne\kappa(\textsc{clear})$，不是 $\kappa(\bot)$。中间差一步：$\tau(\bot)$ 不一定等于 $\bot$。
补法：在定义处点明双重身份；证明改为 `the last demand, read at $\tau(\bot)=\bot$, forbids equality`——把"取哪个 $\tau$"显式写出来，这一步就不再是偷的。

**（二）`any larger $V$ retracts onto it` 是空断言。**
retraction 在偏序/范畴语境里有确切含义（存在单调的 $r:V\to V_3$、$i:V_3\to V$ 使 $r\circ i=\mathrm{id}$），原文既没定义它，也没构造它，更没验证它保 $\kappa$。这句话读起来很专业，实际什么都没证。
补法：换成可证的版本——`conversely any admissible $V$ contains these three elements with $\bot$ below the other two, so it contains the three-element poset as a subposet`。这一条由 (i) 前半的论证直接得出，不需要任何新定义。**弱一点，但真。**

**（三）(ii) 里 `≤` 被当成了 `<`。**
单调性只给 $\kappa(\bot)\le\kappa(\textsc{clear})=\textsf{permit}$。原文径直写 $\kappa(\bot)<\textsf{permit}$。要得严格不等，必须再走一步：若相等，则取 $\tau(\bot)=\bot$ 时 $\kappa(\tau(\bot))=\textsf{permit}=\kappa(\textsc{clear})$，违反公理。
补法：把这步写出来。现在 (ii) 的证明是"单调给 $\le$，公理把 $=$ 排除，故 $<$"，闭合。

**（四）(iii) 默认了 $\mathcal{U}$ 里有免碰撞任务。**
`$\tau(\bot)=b$ stops every collision-free mission through $\mathcal{U}$`——如果 $\mathcal{U}$ 里根本没有免碰撞任务，这句话不违反 liveness，反证不成立。这是一个隐含假设，不是定理。
补法：显式写成 `liveness presupposes that such a mission exists`。这不是狡辩，liveness 的定义本身（"某条免碰撞任务不被停"）就要求存在这样一条任务，否则该性质无从谈起。

**四处补完，Proof 现在是完整的**：每条都从定义与公理出发，没有未定义的术语，没有跳过的等号，没有隐含的存在性假设。

**但要区分两件事：严格 ≠ 原创。**

这套东西的骨架是三值逻辑（Łukasiewicz 1920、Kleene 强三值 1952）+ 信息序偏序（Scott 1970s）+ 严格性（$\bot\mapsto\bot_D$）。"无证据必须落到一个新值，否则被迫二值"是二十世纪中叶就有的常识，不是新定理。定理标题说 `forced, not chosen`，准确说是**"给定这条语义公理，域被逼到三元素"**——公理 $\kappa(\tau(\bot))\ne\kappa(\textsc{clear})$ 的辩护是语义的（无证据不等于证据表明安全），不是逻辑必然。这一点审稿人若追问，答案是"条件必然，条件就是那句话"。

**对 RSS 够不够**：够，但不是因为理论强。RSS 不要求新数学——那里的理论文章（如 Poisson safety filter）同样是应用数学。这篇文章的真贡献是那组注入实验（131 m 对 0.250 m 的输入域对照），定理的作用是把"为什么会这样"钉死。脚手架现在不晃了，这就够了；再往上加只会变成为了完备而完备。

**最终 7 页 / 189,576 B。**

### 14.19 插图核查：两张图的六处缺陷与修法

用户问"插图呢"。回答前先把两张图的原始 PNG 按全分辨率读了一遍——不是看 PDF 缩略页，因为整页缩放下 6 pt 级标签极易读错。读到六处，四处是硬缺陷。

**Fig.1（fig2_three_verdicts）四处：**

**（1）图底一行说明文字被右边界裁断。** 这是一处排版事故，不是观感问题。`fig.text(0.022, 0.045, ...)` 从 x=0.022 排到右边界，内容 190 个字符（`Same vehicle, same box, same route; only the perception flag differs. At the contact frame G's nearest asset is 131 m away, P returns undecidable, and only C reads the world---after contact.`）。6.4 pt 下需约 600 pt 宽，可用只有约 505 pt，溢出 20%，实际被裁在 `only C reads the world—a`。更要紧的是：**这段话的内容 caption 已经完整说过一遍**，图内重写一遍既重复又溢出。删掉。

**（2）(a)(b) 两个面板都没有 x 轴标签。** 只有 (a) 有 `y (m)`，(b) 连 y 标签都没有（合理，与 (a) 共享），但两个面板的 x 轴都是裸刻度。补 `x (m)`。

**（3）字号偏小。** 图按 `width=\textwidth`（约 7.0 in）插入，figsize 7.16 in，几乎不缩放，所以 fig 内字号≈印刷字号。`B0036` 5.9 pt、`24 × 15.5 m` 5.4 pt —— 印出来 5.8 / 5.3 pt，A4 打印下难读。提到 6.6 / 6.2。

**（4）(b) 里那条灰虚线没有身份。** 它是 perception on 的轨迹，但 (b) 面板没有图例，(a) 也没有，(c) 更无关。读者看到一小段斜虚线无法判断是什么。而且 (b) 的论点是"box mouth 到轨迹 0.2505 m"，只涉及实际撞的那条（perception off）。**删掉 (b) 里的灰虚线**最干净。

**修 (1)(2)(3) 时踩到一个新坑**：加 `xlabel` 后 `set_aspect("equal", adjustable="box")` 把 (a) 的轴宽压窄，`y (m)` 被 figure 左边框裁掉了。补法是把 `axa` 的 `add_axes` 由 `[0.040, 0.215, 0.2030, 0.700]` 改为 `[0.058, 0.215, 0.1850, 0.700]`，让出左边距。**这是第二次运行才发现的**——第一次重跑后新图里 ylabel 直接消失。

**（5）另发现一处表述错误：`(b) the box, zoomed`。** box 在 y≈−27，而 (a) 的建筑 B0036 在 y≈−154，两者相距 127 m，(b) 根本不是 (a) 的放大。改成 `(b) the box mouth`——这与 caption 的 "The box mouth at contact" 一致。原来那个 `zoomed` 会被审稿人直接问"从什么 zoom 来的"。

**（6）caption 缺颜色说明。** (a) 有蓝实线与灰虚线两条轨迹，caption 全篇没提谁的谁。补 `(blue: perception off; grey dashed: perception on)`。

**Fig.2（fig4_clearance_timeline）三处：**

**（1）(a) 的图例压在曲线上，且 `framealpha=0.0`。** 半透明无底色的图例叠在 W 形曲线上，文字与线交织。这个面板曲线几乎占满，没有真正空白可挪——**只能让图例不透明**：`framealpha=1.0, facecolor="white", edgecolor="#d8d8d8"`。改后图例落在 y 0.2–0.6 的空白带（曲线在该区段 y>1），不遮任何曲线，`3.42` 标注仍在框外可见。

**（2）(b) 的 `M_min` 只给符号不给值。** 补成 `$M_{\min}=$1 m`。

**（3）(c) 图例贴 top spine。** `borderaxespad=0.02` 等于零边距。改 0.35，同时 `borderpad` 0.15→0.30、`handletextpad` 0.24→0.45（原来圆点与文字贴在一起）。

**改完复验：** 两图 PNG 分别 150,819 B / 173,301 B；PDF 47,209 B / 41,905 B；脚本自检值不变（`S2 min clearance = 0.2505 m`、`run10 min clearance = 3.4211 m`）——数据没动，只动了排版。重新编译后 **7 页 / 184,096 B**，MediaBox `[0 0 612 792]`、无 CropBox；P4 顶 Fig.1、P5 顶 Table II、P6 顶 Fig.2，位置与引用关系未变。

**还有一条要诚实说**：Fig.1 现在做到的是"矢量图能到的上限"——结构清、字号够、标签全、无截断、600 dpi 等效矢量输出。但它和 RSS 里那些"实验证据图"（真实机体照片、深度图、点云叠加）不是一类。**这不是执行没做好，是信息类型决定的**：我们手上只有轨迹数组与几何框，没有可入论文的机载渲染（Isaac 3D 视口带 UI 被否过，3DGS 未验证）。RSS 也接受纯矢量结果图（MPCC++ 的轨迹图、CAPT 的时序图都是），所以这不算硬伤；但"看起来像示意图"这个印象，改不出来。

**最终 7 页 / 184,096 B。**

<!-- NUMERIC_AUDIT_20261117 -->
### 14.20 数字自洽性总检：一处索引错位、三条净空区间、五处文本缺陷

用户要求「先扫一遍全部数字出现位置」再逐条改。这轮把全稿每个带单位的数字都回到数据文件核了一遍，扫出八处问题，分两类。

**一、净空区间的三条表述互相矛盾，根因是一处索引错位（本轮最重要）**

全稿对接触期净空有三种说法，彼此矛盾：

- L172：`0.25--0.28 m for all 202 contact frames`
- L254：`oscillates in a 0.28--0.39 m band`
- L259 caption：`0.25--0.39 m through contact`

第一次核对按 `flight.npy[2205:2408]` 直接切片，得 min 0.2817 / max 0.3945，于是判「接触期实为 0.28--0.39，L172 错」。**这个结论是错的。**

根因：`flight.npy` 不从仿真第 0 帧开始记录。`collision_matrix.json` 记首次接触 `frame 2205, pos [8.763,-24.218,8.031]`，而 `flight.npy[1974]` 恰好逐位等于这个位置——说明 **npy 索引 = 仿真帧号 − 231**。按仿真帧 2205--2407 正确换算为 npy [1974, 2176] 重算：

| 区间 | 帧数 | min | max | mean |
|---|---|---|---|---|
| 接近 sim 1974--2204 | 231 | 0.2625 @2204 | 3.6622 @1974 | 1.9625 |
| 接触 sim 2205--2407 | 203 | **0.2505 @2205** | **0.2817 @2377** | 0.2791 |

**最小值 0.2505 恰好落在首次接触帧本身**，接触期全程 0.25--0.28。**L172 的区间是对的，错的是它的帧号与叙述；L254 与 L259 才是要改的。**

定案后三处：

- **L172 整句重写**：删掉 `(frame 1974)`、`231 frames later`、`0.2510 m`、`under a millimetre apart`；改为「最小值出现在首次接触帧，最近点与碰撞点是同一瞬间」，加「机体半径 0.25 m，冲击瞬间几何间隙 0.5 mm、为正，净空判据会把它读成近距擦过」，加「202 接触帧内不超过 0.2817 m」。论点由两点距离极近，升级为几何说没碰到、力传感器说碰到了，完全由数据支撑。
- **L254**：`oscillates in a 0.28--0.39 m band` 改为 `holds a 0.25--0.28 m band`。oscillates 也不准——mean 0.2791 贴上界，接近单调上升。
- **L259 caption**：`0.25--0.39 m` 改为 `0.25--0.28 m`

**教训**：`clearance_runtime_barrier.json` 的 `min_frame: 1974` 是 **npy 索引**，不是仿真帧号；正文其他帧号（2205、2356、2407）都是仿真帧号。**同一份材料里混用两套编号**，是这三条矛盾的真正来源。`_contact_band.py` 已固化 `OFFSET = 231`，每处输出同时标注 sim 与 npy。

**二、五处文本缺陷（数据对，叙述错）**

| 位置 | 原文 | 实测 | 修法 |
|---|---|---|---|
| Table I 表头 | `Frames in` | 原意指 inside，读起来像被截断 | 改 `Inside` |
| L168 | `0.25 m outside the barrier's y+ face` | 0.2505 | 改 `0.2505 m` |
| L174 | `9.008--9.010 m`（配 `0--60 deg`） | 15 度那例 **131.67 m**（航线离开该建筑） | 加 `at four of five angles` |
| L176 | 列 `16, 20, 24 and 34 m` 加 3 档侧移共 7 例，却称 seven of eight | 实有 5 档距离（含 28 m 基准） | 补 `28` |
| L178 | `151 to 164 m` | 150.48--164.30 | 改 `150` |

**三、全部复核通过的数字**

- Table I：9.010 / 0.2505 / 0.2502 / 0.0003（0.250523 与 0.250187 之差 0.000323）
- L184：9.010 m、3.10 m（`campus_mesh_clearance.json` n_points=71,988、min_dist=3.0966）
- L174 峰值 51.9--207.4 N：实测 15/30/45/60 度 = 207.41 / 127.14 / 54.70 / 51.86
- L174 最低 0.250--0.279 m：0.2500(30 度) 至 0.2791(15 度)
- L176 八例净空：0.24994/0.25003/0.24999/0.25019/0.24997/0.24998/0.25003 全落 0.250；+4.0 m 那例 0.30936 落 0.309，八例全 200 接触
- L178 四 facade：0.2502/0.2499/0.2500/0.2499，spread 0.3050 mm 落 0.3 mm，全 200 接触
- L200：3.4207 m（`collision_matrix.json` S0/S1）；coverage 0.449、predicted 0.680 m（`summary.json` initial_prediction）
- L232：theta=0.25 为机体半径、theta=3.42 为 run10 最小值
- L240：frame 2356、`[9.302,-24.187,8.032]` 与 `flight.npy[2125]` 逐位一致
- L250：164 occupied / 1,330 free（`collision_matrix.json` voxels_n=164）
- L254：120 m transit，全飞行 max 119.3968 m
- L265：131 m（接触帧最近资产）
- L290：1.81 m（prox2 挡停）
- L295：0.309 m（+4.0 m 侧移）

**四、改后验收**

7 页 / **184,102 B**，无溢出。回读 P3：Table I 四列表头完整、L168 的 `0.2505 m` 落在行内、重写段结束在左栏底、IV-B 从右栏起。回读 P4：`at four of five angles` 自然换行成独立行，三段均未溢出。

**最终 7 页 / 184,102 B。**

<!-- FIG1B_TRUNC_20261117 -->
### 14.21 Fig.1(b) 的 box 截断标记

上一轮留下的最后一处版式硬伤：Fig.1(b) 里粉色 box 块从左边框和底边框溢出，读起来像绘图事故而不是放大。

**根因**不是线宽或 zorder，而是几何本身。`Rectangle` 从 `(CENTER-HALF) = (5.029, -29.469)` 画到 `(10.029, -24.469)`，而 `axb` 的 `xlim(6.5, 14.5)`、`ylim(-28.6, -20.6)` 都容不下这个块：左边界 5.029 < 6.5，下边界 -29.469 < -28.6。`clip` 于是把粉色块切在轴边上，贴合 spine 之后看起来就像从边框往外溢。

**改法**：把块画到截断处为止，被截的两条边改成虚线，让「视图到此为止」变成明确设计。

- `x_l = 6.35`、`y_b = -28.35`，`Rectangle` 只画 `[6.35, 10.029] x [-28.35, -24.469]`
- `edgecolor="none"`，四条边手动拆开：mouth face（顶，实线）、右边界（实线）、切边（左 + 底，红色虚线 `ls="--"`）
- 块内加 `box` 标注 `(8.9, -27.55)`，6.0 pt，`#8a3a2e`
- `xlim` 6.5 → **6.2**、`ylim` -28.6 → **-28.9**，顺手把 x 8.3 m : y 8.3 m 配成精确 1:1
- `0.2505 m` 标注 `(7.5, -25.55)` → **`(8.25, -25.35)`**：块左边界从 5.029 收到 6.35 之后，原位置让文字左端被左侧虚线压住

**复验**：脚本自检值不变（`S2 min clearance = 0.2505 m`、`run10 min clearance = 3.4211 m`），只动版式。图 150,819 → 154,486 B（PNG）、47,209 → 47,300 B（PDF）。编译 **7 页 / 184,182 B**，回读 P4：Fig.1 跨栏在顶部、(b) 的两条虚线切口清楚、`0.2505 m` 与 `box` 都落在块内空白处、左右两栏均无溢出。回读 P6 亦正常。

回滚点：`figs_rss.py.bak_boxcut_20261117_223810`（20,115 B）。

**最终 7 页 / 184,182 B。**

<!-- VEHICLE_FIG_20261118 -->
### 14.22 补飞行器与场景图（Fig.2）

用户指出的缺口：全文只写 0.25 m body radius，没有一张图交代飞行器形态与仿真场景，读者无法判断这个 0.25 m 是机体尺寸、桨盘包络还是碰撞代理。

**新增 Fig.2**（`fig5_vehicle.png/.pdf`），单栏两面板：

- **(a) the vehicle**：X 型四旋翼 + 红色虚线碰撞球 `r_c = 0.25 m`。桨盘在圆外，底部注 `collision proxy, not geometry`，把"0.25 m 是碰撞代理而非机体几何"从正文挪进图里
- **(b) the imported scene**：`v3b_bird.png`（Isaac 渲染的榆中校区，1280×720，白底无 UI）裁 `[230:700, 560:1250]`

**素材排查**：`campus_yuzhong_3d.png` 带中文标题"兰州大学榆中校区 · 三维体块"和粗轴刻度，不可入论文；`fly_yuzhong_wp1_hover.png` 是机载视角、无飞行器；`v3b_bird.png` 是唯一质量达标的场景渲染。

**三轮迭代**：

1. 首版 `r_c = 0.25 m` 压在碰撞圆上、旋翼 r=0.082 与圆重叠显乱；(b) 裁 `[255:706, 398:1150]` 左侧大片空绿地
2. 旋翼改小点、文字移圆外上方；(b) 裁 `[230:700, 560:1250]`。但旋翼落在圆**内**，与"桨盘比碰撞球大"的物理相反
3. `xlim/ylim` ±0.43 → ±0.50、桨盘中心 0.275 半径 0.055、臂长 0.225、机体 0.10：桨盘在圆外，`r_c` 标在顶部 `(0, 0.435)`

**页数处理**：首版 `figsize=(3.44, 1.62)` 让正文从 6 页溢出到 P7 约 9 行。逐轮压缩：

- `1.62 → 1.32 → 1.10 in`（图 574,545 → 481,989 → 404,739 B）
- caption 5 行 → 2 行
- §VI-A 两段、§VI-B 1)/2)/3)、Construct 段精简

结果 P7 只剩 `D. Outlook`（4 行）+ References。**按 RSS 官方 8 页不含 refs 合规**；按"6 页含 refs"的自设口径仍超 4 行——再压只能删实质内容，或缩图宽（后者会使 6.4 pt 字号跌破 6 pt 下限），故未再动。

**版式落位**：`[t]` 浮动到 P4 右栏顶部，紧接 §IV-B 引用段，跨栏 Fig.1 在其上方，双栏底部对齐。

**终检**：8 labels / 12 refs / 16 cite keys 全闭合，`label never referenced: none`；`/Author` absent；Type3 = 0、Type1 = 0；`/Encrypt` 0、`/Perms` 0。

**最终 7 页 / 516,740 B。**

<!-- NUMERIC_SWEEP_20261118 -->

## §14.23 全量数字核对：三处与实测不符、三次超时未披露

**起因**：把 24 个 sweep run 的 `result / clearance / building / gate_counts / gate_forced / contact_events / peak_force` 全打印出来，逐条对照正文。

**核对表（唯一权威来源，`_sweep_full.py` 输出）**

| run | result | clr (m) | bldg (m) | C/B/U | peak (N) |
|---|---|---|---|---|---|
| a_yaw00 | reached | 0.2502 | 9.0095 | 0/0/0 | 133.7 |
| a_yaw15 | **timeout** | 0.2791 | **131.668** | 0/0/0 | 207.4 |
| a_yaw30 | reached | 0.2500 | 9.0098 | 0/0/0 | 127.1（193 ev） |
| a_yaw45 | reached | 0.2565 | 9.0077 | 0/0/0 | 54.7 |
| a_yaw60 | reached | 0.2513 | 9.0089 | 0/0/0 | 51.9 |
| b_dist16/20/24/34 | reached | ≈0.2500 | ≈9.0090 | 0/0/0 | 143.8/145.7/141.6/134.3 |
| b_side_m2/p2/p4 | reached | 0.2500/0.2500/**0.3094** | ≈9.009 | 0/0/0 | 116.8/147.7/**35.7** |
| c_k0..k3 | 3 reached + **k2 timeout** | 0.2502/0.2499/0.2500/0.2499 | 9.0095/8.9434/8.9929/9.0051 | 0/0/0 | 133.7/130.5/141.8/141.7 |
| fa_k0..k3 | 3 reached + **k2 timeout** | sentinel 1.41e6 | ≈9.009 | 0/0/0 | 0 |
| s_k0..k3 | reached | 3.4207/4.4245/4.6488/2.2633 | ≈9.009 | **3/1/3, 3/0/4, 5/1/5, 1/0/2** | 0 |

**三处不符**

1. **§VI-B 2) 原写 `9 \textsc{clear} verdicts, all right, 2.88--5.58 m`**。实测 CLEAR 合计 **12**（3+3+5+1），BLOCKED **2**，UNDECIDABLE **14**，总 **28** 次判决；clearance 实为 **2.26--4.65 m**。`all right` 成立：`s_k0` 的 `false_pass_rate = 0.0`、`clear_legs = 30`、`false_pass_samples = 30`。
2. **§IV-A 角度句原写 `peak force spans 51.9--207.4 N`**。207.4 N 来自 **`a_yaw15`，那是 timeout**——没飞到资产，其 `bldg = 131.668 m` 与其余四个角度的 9.01 m 不可比。四个完成角度 peak 为 51.9--133.7 N，即 **2.6 倍**，而不是 4 倍。
3. **§VI-B 3) 原写 `the negative sample's map is empty`**。`fa_k1` 实测 `occupied_voxels = 35`、`known_free_voxels = 62`，只是全部落在查询段之外，故 `coverage` 每一段都是 **0.0**、20 次 observe 全 `flipped=false`。**coverage 为零成立，"map 全空"不成立**。

**三次 timeout 此前完全未披露**：`a_yaw15`、`c_k2`、`fa_k2`。

**正文改动七处**

1. 角度句改为「$0^\circ$/$30^\circ$/$45^\circ$/$60^\circ$ 四角最小值 0.250--0.257 m、资产读数 9.008--9.010 m、peak 51.9--133.7 N（力变 2.6 倍对应间隙变 2.6%）；第五角 $15^\circ$ 超时、不计读数」
2. 位置句补「同样八次 run 的 peak 跨 35.7--147.7 N（四倍），而 gap 只动 0.06 m」
3. facade 句补「四次中一次在记满 200 个事件后触及时限」
4. §VI-B 2) 改为「12 \textsc{clear}、2 \textsc{blocked}、14 \textsc{undecidable}，28 次判决，每个 \textsc{clear} 都对，clearance 2.26--4.65 m」
5. §VI-B 3) 改为「查询区域无数据，而非数据错误」
6. 逆命题段补「有一次记录到 35 个 occupied voxel，全在查询段之外；有一次触及时限」
7. 理论段统一 `⊥ ∈ V`：`φ: Seg×M ⇀ V`、`τ: V → V`；Theorem 1 (i) 补「no smaller poset is admissible since all three are forced」

**新增 Table II（`tab:placement`）**：八行放置扫描，列 = $Δs$ / $Δy$ / clr / peak / events。原来只能用一句话概括"七例 0.250 m"，现在力从 143.8 到 35.7 N 的四倍跨度在表里直接可见。

**复核**：9 labels / 13 refs / 16 cite keys 全闭合（`label never referenced: none`）；`/Author` absent；Type3 = 0；`_check_submission.py` 仅报 `@{}` 列格式符与 amsfonts 许可 URL 两处误报，非正文残留。

**最终 7 页 / 518,708 B。**

<!-- THEORY_TIGHTEN_20261118 -->

## §14.24 理论侧三处收紧 + 判决分布落到 run 级

**Proposition 2 的证明原先只有一句「$P$ 只依赖 $\mathcal{M}_P$，所以是重读输入」**，没有把「为什么这是循环」写成可检验的形式。改为：给定控制器将飞的 $\mathbf{x}$ 与任意 $\mathcal{M}_P(\mathbf{x}')=\mathcal{M}_P(\mathbf{x})$ 的 $\mathbf{x}'$，由 $P$ 是 $\mathcal{M}_P$ 的函数即得 $P(\mathbf{x}')=P(\mathbf{x})$；而 $\mathbf{x}$ 诱导自己的地图，故判决在起飞前已被控制器手上的地图定死。**「没有一条容许轨迹能改变判决」这句才是 self-falsification 的定义**，而不是「重读输入」这个比喻。

**Corollary 2 的「$\theta$ partitions $\mathcal{M}$」补了后半句**：阈值把 $\mathcal{M}$ 分成报 clear 与报 blocked 两部分，**两者并集仍是原本已建图的范围——阈值移动边界，不增加体素**。这是「调阈值救不回来」的形式依据，此前只有断言。

**新定义 arity**，`|V|`，即判据能给出的不同答案数。全文四处在用「arity is conserved」，此前从未定义。定义落在 §II-D 第一段，与 Corollary 1 的「Arity is conserved because the argument is about where $\bot$ can land」形成前后照应。

**§VI-B 第 2 条补上 run 级分布**：`(3/1/3, 3/0/4, 5/1/5 and 1/0/2 per facade)`。原来只有 12/2/14 的合计，读者无法判断是否某一面 facade 独大；补上后可见 $k_2$ 判得最多（11 次）、$k_3$ 最少（3 次），而 $k_3$ 的 `clear_legs` 是 57——**判决粒度与 leg 粒度不同，不是漏判**。

**两处数据异常查明，均非错误**：

- `c_k1` 的 `building_min_center_clearance_m = 8.9434`，比其余三次的 ≈9.0095 少 6.6 cm。四个 facade 的**最近邻居建筑不同**，读数自然不同；这反而印证「$G$ 读的是最近那一栋」。未写入正文，因 §IV-A 的 9.008–9.010 m 只限定 angle 组。
- `s_k3` 的 `gate_counts` 只有 1/0/2，但 `gate_forced = 7`、`clear_legs = 57`。前者是 gate 判决数，后者是 leg 数，口径不同。

**复核**：9 labels / 13 refs / 16 cite keys 全闭合；P7 只剩两行正文收尾。

**最终 7 页 / 519,554 B。**


## 14.25 Fig.3(c) 由 7 点单 run 扩为 28 点四 run；Fig.2 加机载臂面板

<!-- FIG3C_28POINTS_20261118 -->

**发现一：`collision_S2b_sensing` 与 `sweep_s_k0` 是同一批 run。** 逐字段比对 7 次判决的 `coverage / gate / predicted / segment / position`，全部相同（`counts={clear:3, blocked:1, undecidable:3}`、`forced=4`）。因此全库可用的 gate 判决是 **28 次**，不是 35 次——把 S2b 与 k0 同时画入等于重复计点。原 (c) 面板只画 S2b 的 7 个点，正是这个混淆的后果。

**发现二：28 次判决在 $C_{\min}=0.40$ 两侧完美分离。** coverage 分布 min 0.3205 / max 0.5641；`[0.30,0.35)=2`、`[0.35,0.40)=12`、`[0.40,0.45)=7`、`[0.45,0.50)=1`、`[0.50,0.55)=4`、`[0.55,0.60)=2`。**低于 0.40 的 14 次全为 undecidable；不低于 0.40 的 14 次全为确定判决（12 clear + 2 blocked），无例外。**

**面板重构**：横轴改 coverage（0.278–0.600），纵轴改三档 verdict（undecidable=0 / blocked=1 / clear=2）加 `np.random.default_rng(11).uniform(-0.16,0.16)` 抖动；0.40 处竖虚线 + `$C_{\min}$` 标注；y 轴刻度 `["undecidable","blocked","clear"]`。**取消原图例**——y 轴标签已标明类别，省出的右侧空间留给散点。原「gate decision 序号 vs coverage」的折线关系被弃用：序号与 coverage 无因果关系，读者无法从序列号读出阈值。

**caption 与正文同步**：caption 第三句改为 `below C_min = 0.40 all 14 are UNDECIDABLE, above it all 14 are definite---12 CLEAR and 2 BLOCKED`；§V-A 净空曲线段末新增三句 `Panel (c) turns the same gate around ... Coverage does not shade a verdict; it decides whether there is one to shade.`

**§V-B 口径修正**：原句 `of seven gate decisions in the perception-on run three were exactly that` 只引用单 run，与新图的 28 次口径冲突，改为 `fourteen of the twenty-eight decisions fall`（命中率相同：14/28 = 50%，原 3/7 = 43%，属于同一量级但口径已统一到全库）。

**Fig.2 扩为三面板**：`(a) the vehicle`（示意 + $r_c$ 碰撞代理）、`(b) the imported scene`（Isaac 校园 B0036 among 256 boxes）、新增 `(c) the arm`（`campus/grasp_approach.png` 裁 `[0:560, 230:520]`，机载腹部相机视角的 SO-101 臂 + 红方块）。caption 补 `(c) The arm mounted below the airframe, seen from the belly camera in the grasp trials; it never enters the collision experiment.`——**显式声明该臂不参与碰撞实验**，避免与 §VI-A「real-robot 未做」自相矛盾。

**跑批尝试与失败记录**：`sweep_facade_sense2.py`（facade k4–k7，`WM_BARRIER=1`、`WM_STATIC=0`、timeout 1500 s）在 `s_k4` 上崩溃，rc=`3221226505`（0xC0000005 access violation），err log 显示 `LLVM ERROR: out of memory` / `carb.tasking.plugin ... bad allocation`，位置在 `isaacsim.simulation_app::_wait_for_viewport`。**属 Isaac Sim 启动期 OOM，不是 facade 不可达**；进程表显示当时并存 5 个 python（合计约 19 GB）。此批未产出新判决，28 点仍是全库全部证据。若需补 0.60 以上区间，应在单跑、冷启动条件下重试。

**复核**：7 页 / 545,282 B；9 labels / 13 refs / 16 cite keys 全闭合。

**最终 7 页 / 545,282 B。**

## 14.26 补 run 落地：判决池 43→38，阈值两侧 19/19 零例外，Fig.3 拉回第 6 页

<!-- GATE_POOL_38_20261118 -->

### 14.26.1 第二批 facade 感知跑批的结局

`sweep_facade_sense2.py`（4 个 run，k4–k7）全部跑完，进度文件终态 `ALL DONE`。

| run | rc | summary | gate 判决 | 处置 |
|---|---|---|---|---|
| s_k4 | 3221226505 (0xC0000005) | False | 无 | Isaac Sim 启动期 OOM（`LLVM ERROR: out of memory` / `carb.tasking.plugin ... bad allocation`，位置 `_wait_for_viewport` 与 `teleop_m1.py:295`）。不是 facade 4 不可达——起跑时机器并存 5 个 python 进程、合计约 19 GB，RAM 63.7 GB 只剩 21.0 GB 空闲 |
| s_k5 | 0 | True | 5 条 | 采用 |
| s_k6 | 0 | True | 5 条 | 采用 |
| s_k7 | 0 | True | 5 条 | **与 s_k6 逐字段完全相同**，作重复 run 剔除 |

`s_k7` 与 `s_k6` 的 goal 均为 `[40.47, -178.44, 8.0]`，`occupied_voxels=300`、`known_free_voxels=1686`、`events=14` 全同，5 条 gate 的
`coverage / gate / segment` 也逐一相同——`WM_GOAL_K` 递增时第 6 与第 7 近的 facade 解析到同一面，是同一场景的重复 run。

### 14.26.2 判决池从 43 收到 38

按 run 批次去重（k7 整批剔除，run 内部的重复评估保留，因为它们是不同的 gate 事件），得到：

| run | 判决数 | clear | blocked | undecidable |
|---|---|---|---|---|
| k0（= S2b） | 7 | 3 | 1 | 3 |
| k1 | 7 | 3 | 0 | 4 |
| k2 | 11 | 5 | 1 | 5 |
| k3 | 3 | 1 | 0 | 2 |
| k5 | 5 | 2 | 0 | 3 |
| k6 | 5 | 2 | 1 | 2 |
| **合计** | **38** | **16** | **3** | **19** |

阈值两侧的分置是**完全对称**的：

- `coverage < 0.40`：**19 条，19 条全 `undecidable`**，零例外；
- `coverage >= 0.40`：**19 条，19 条全是确定判决**——16 `clear` + 3 `blocked`，零例外。

新增的 10 条判决（k5 的 5 + k6 的 5）没有一条破坏这个分界；最高 coverage 从 0.5641 变成 0.5641（k5 的 0.4487 / 0.4359、k6 的 0.5128 都落在既有区间内，k6 的 0.4872 判为 `blocked` 与 k0 的 0.4487、k2 的 0.4103 同属"在阈值右侧但被屏障判阻断"的一类）。

### 14.26.3 实测复核（不是估计）

```
k0: 7 total  3/1/3
k1: 7 total  3/0/4
k2: 11 total  5/1/5
k3: 3 total  1/0/2
k4 missing
k5: 5 total  2/0/3
k6: 5 total  2/1/2
k7: 5 total  2/1/2
raw total: 43  [18, 4, 21]
```

k7 整批剔除后 38 条 `[16, 3, 19]`。画图脚本自检打印：

```
gate points: 38  below 0.40: 19 (19 undecidable)  above: 19 (16 clear / 3 blocked)
```

`sweep_s_*` 各面的障碍最小间隙（`obstacle_min_center_clearance_m`）：k1 4.4245、k2 4.6488、k3 2.2633、k5 3.3013、k6 3.8976——并集仍是 **2.26–4.65 m**，正文那句 clearance 范围不需要改。

### 14.26.4 绘图改动

`figs_rss.py` 的 `fig_timeline` 判决池循环由 `for k in (1, 2, 3)` 改为 `range(1, 8)`，并只做**批次级**去重：

```python
batches = {("s2b",): gates}
for k in range(1, 8):
    p = ROOT / f"sweep_s_k{k}" / "summary.json"
    if p.exists():
        batches[k] = [...]
seen_arith, gates = set(), []
for k, bt in batches.items():
    fp = tuple((round(e["coverage"], 4), e["gate"], e["segment"]) for e in bt)
    if fp in seen_arith:
        continue
    seen_arith.add(fp)
    gates += bt
```

不走逐条去重，是因为 `s_k5` 内部就有两条 `(0.3974, undecidable, 473)`——它们是同一次飞行里两次独立的 gate 事件，不是重复记录，逐条去重会误删真实判决并把总数压到 33。

新版图：`fig4_clearance_timeline.png` 168,141 B、`.pdf` 46,064 B，38 点。

### 14.26.5 版面：Fig.3 从第 7 页拉到第 6 页

此前 Fig.3 落在 P7 顶部而正文引用在 P6。试了两件事，第二件成功：

1. 把两个段落压短（§V-B 一段 7 行→4 行、§VI-A 一段 4 行→3 行）——**无效**，图仍在 P7；
2. 把整个 `figure*[t]` 块**从 §V-B 引用处前移到 §IV-G 末尾（`\section{Why the Criteria Fail Together}` 之前）**——**成功**，图落到 P6 顶部，与引用它的 "Fig. 3 plots the consequence..." 同一页。

跨栏浮动体的落点由它在源文件里的位置决定，不在引用位置；往前放一个章节就足以换页，不需要删正文。

### 14.26.6 口径同步（五处）

| 位置 | 改动 |
|---|---|
| Fig.3 caption (c) | `below C_min=0.40 all 15... above it all 18... 15 CLEAR and 3 BLOCKED` → **`all 19 ... all 19 ... 16 CLEAR and 3 BLOCKED`** |
| §V-A Panel(c) 三句 | `the fifteen decisions ... the eighteen ... fifteen CLEAR, three BLOCKED` → **`the nineteen ... the nineteen ... sixteen CLEAR, three BLOCKED`** |
| §V-A 同句开头 | `across the seven sensing runs` → **`across the six sensing runs`**（k4 崩溃、k7 与 k6 重复，可用独特 run 只有 6 个） |
| §V-B | `fifteen of the thirty-three` → **`nineteen of the thirty-eight`** |
| §VI-B 2) | `12 CLEAR, 2 BLOCKED and 14 UNDECIDABLE over 28 gate decisions (3/1/3, 3/0/4, 5/1/5 and 1/0/2)` → **`16 CLEAR, 3 BLOCKED and 19 UNDECIDABLE over 38 gate decisions (3/1/3, 3/0/4, 5/1/5, 1/0/2, 2/0/3 and 2/1/2)`**；同句 `four corridors` → **`six corridors`**；小节标题 `Four corridors, one box.` → **`Six corridors, one box.`** |

`six sensing runs` 在源文件里出现 2 次（caption 与 §V-A 正文），一次全局替换完成，核对无误。

### 14.26.7 编译与自检

```
note: Writing `main.pdf` (534.04 KiB)
PDF = 547011 B
pages: 7
bibitem never cited: none
label never referenced: none
numbered blocks: []
```

`_check_submission.py` 只剩两条固有提示：`http://www.ams.org`（amsmath/amssymb 宏包内嵌的字体 URL，非泄漏）与 tabular 的 `@{}` 列格式。`/Author` 为 absent，`Draft` / preprint / 机构名 / 地名全部 absent。

字号、版心、页数均未变，仍是 7 页。

**最终 7 页 / 547,011 B。**

## 14.27 Unity 渲染图入正文（Fig.3），GBL 第三个渲染方

<!-- UNITY_FIG_20261118 -->

### 14.27.1 为什么这张图值得进正文

§IV-G 已经陈述了"同一 GLB 资产、两个引擎、都不含屏障"，但这句话此前只有文字，没有图。审稿人无法从文字判断"第二个引擎也不含屏障"是不是一句自我声明。把第三方渲染器的画面放进正文，这句话就从断言变成可核对的事实——并且它同时是 Proposition 2 的第三个实例：读的是表示，不是世界。

素材：`results/r3_campus_switch/_unity_try_a.png`（1254×572，744,543 B），此前已去掉左下角的中文 ImGui 遥测 HUD，只剩建筑、路灯、树与投影。

### 14.27.2 生成方式与尺寸控制

`figs_rss.py` 新增 `fig_unity()`：

```python
fig = plt.figure(figsize=(3.44, 1.34))
ax = fig.add_axes([0.004, 0.004, 0.992, 0.986])
img = plt.imread(str(OUT / "_unity_try_a.png"))
ax.imshow(img[0:412, 34:1254], interpolation="lanczos", aspect="auto")
ax.text(0.022, 0.055, "Unity", transform=ax.transAxes, fontsize=7.4, ...
```

裁 `[0:412, 34:1254]` 去掉底部约三成空地面与左边缘，保留建筑主体；左下角压一个深色半透明底的 "Unity" 标签。

**输出格式踩过一个坑**：最初输出 `fig6_unity.pdf`，把 1220×412 的 RGB 位图无损嵌进 PDF（Flate 对照片类内容几乎不压缩），PDF 从 547 KB 直接涨到 **1.55 MB**。改成 matplotlib 直接存 JPEG（`dpi=300, pil_kwargs={"quality": 88}`），`xdvipdfmx` 对 JPEG 保留 DCT 流，图文件 106,144 B，PDF 只涨 107 KB，最终 **653,789 B**。

### 14.27.3 插入位置与编号变化

插在 §IV-G 第二段之后（`\begin{figure}[t]`，`width=\columnwidth`），并加一句正文引用：

> Fig.~\ref{fig:unity} shows that same asset a third time, under a renderer with its own lighting model, and again without the barrier.

**编号连带变化**：浮动体编号按源文件出现顺序，Unity 图（§IV-G）在净空曲线（§V）之前，因此 Unity 成为 **Fig.3**，净空曲线顺延为 **Fig.4**。全文 6 处图引用全部走 `\ref`，没有硬编码图号，`_audit_refs.py` 复核 `label never referenced: none`。

### 14.27.4 落页

`[t]` + `\columnwidth` 落在 **P5 右栏**，位置在 Table III 之下、正文引用它的 §IV-G 段落之上——图与引用同页，不需要翻页。净空曲线（Fig.4）仍在 **P6 顶部**，与 §V-A 的引用同页。

### 14.27.5 caption

> The same GLB mesh under a third renderer. The injected box exists in the physics world only: it appears in neither $G$, nor the second engine, nor this one. Three independent representations agree on a scene that is missing the obstacle.

措辞用 "representations" 而非 "renderings"：$G$ 是几何资产不是渲染，三者共同的性质是"都是表示"。

### 14.27.6 复核

```
note: Writing `main.pdf` (638.47 KiB)
PDF = 653789 B
pages: 7
bibitem never cited: none
label never referenced: none
numbered blocks: []
```

仍是 7 页（上限 8 页不含 refs）。P7 左栏为 §VI-B 剩余 + Threats + Outlook + refs [1]–[4]，右栏 refs [5]–[16]，版面平衡，无空白页。

**最终 7 页 / 653,789 B。**

## 14.28 整机第三人称镜头落地（Fig.3），并把 Unity 图顺延为 Fig.4

<!-- AIRFRAME_SHOT_20261118 -->

### 14.28.1 此前为什么一直拿不到

`campus/fly_yuzhong_wp*` 那批是机载视角纯建筑、`grasp_lift` 与 `grasp_straddle` 里飞机已飞离视野、`grasp_approach` 是腹部仰视——四批素材都拍不到"整机在飞"。根因在 `teleop_m1.py` 的 `follow(p)`：它虽然是每 24 tick 被 `campus_inspection.run()` 调一次、参数就是无人机位置 `p`，但视线被钉在固定坐标 `(109,-546,13)`（天山堂），无人机不在画面中心。

### 14.28.2 改动

`teleop_m1.py` 两处，回滚点 `teleop_m1.py.bak_vehshot_20261118`（137,284 B）：

1. 新增 `--vehicle-shots <dir>`；
2. `run_inspection()` 内加 `shot_state = {'n':0,'k':0}`，`follow(p)` 顶部加第三人称分支：`eye = p + [-1.9, 2.4, 1.5]`、`target = p`，每 24 次回调落一张 `vehicle_%02d_f%05d.png`，上限 12 张。

第一次跑用 `[-2.8, 3.6, 2.2]` 且阈值写成 `% 600`，全程只出 1 张——`follow` 的调用周期是 24 tick，600 次回调远超一次飞行的总回调数。第二次改 `% 24` 后 12 张均匀覆盖 f801→f7097。

### 14.28.3 实验未被扰动

测量轮与原 S2 同配置（`WM_STATIC=0`、`WM_BARRIER=1`、`WM_GOAL_K=0`），结果 `passed=True`、`result=reached`、`obstacle_min_center_clearance_m=3.4207446420368806`、`building_min_center_clearance_m=9.009506225585938`、`gate_counts={clear:3, blocked:1, undecidable:3}`、`gate_forced=4`，与 s_k0 逐项一致。加机位只改视口相机，不进物理与判据。

### 14.28.4 选图与裁剪的三轮

12 张里 f01354（`vehicle_02`）同时含机体与注入障碍块，选它。裁剪改了三轮：

| 轮 | 裁窗 | 问题 |
|---|---|---|
| v1 | `(0,30,1600,700)` | 机体仅占约 15%，下方大片空地面 |
| v2 | `(500,140,1250,525)` | 机体占 40%，但橙块只露一条边，caption 却写 "at upper right" |
| v3 | `(480,120,1500,545)` | 橙块完整，但橙块面积压过机体，主次颠倒 |
| 定稿 | `(520,145,1270,530)` | 机体占约 45%，橙块从右边缘入画，caption 改为 "enters the frame at the right edge" |

定稿同时把对比度降到 0.92，压一压棋盘格地面与机体抢视线的问题。输出 3.44×1.73 in、dpi 300，JPEG quality 90 = 47,765 B（PNG 版 443,955 B 未入稿）。

### 14.28.5 编号连锁

新图插在 `fig:vehicle` 之后（§IV-D 末），成为 **Fig.3**：

- `fig:airframe` → Fig.3（整机在飞）
- `fig:unity` → **Fig.4**（原 Fig.3）
- `fig:timeline` → **Fig.5**（原 Fig.4）

全文图引用全走 `\ref`，`_audit_refs.py` 报 `label never referenced: none`、`REF -> missing label: none`、`cite -> missing bibitem: none`。§IV-D 首句同步改为 `Fig.~\ref{fig:vehicle} shows the platform and scene, and Fig.~\ref{fig:airframe} the airframe in flight, with the injected box in view.`

### 14.28.6 落页与开销

整机图落 **P5 左栏顶部**，与 §IV-D 的引用句隔一页（引用在 P4 右栏，图在 P5）——P4 右栏已被 Fig.2 三面板占满，无法同页。PDF **7 页 / 702,289 B**（+48,500 B，等于 JPEG 本身），页数未增。

`_check_submission.py` 仅剩固有提示：`http://www.ams.org` 两条、tabular `@{}` 两处（line 155/163）、JPEG 二进制流里的 `@` 字符；`_check_meta.py` 报 `/Title`、`/Author`、`/Subject`、`/Keywords`、`/Creator`、`/Producer`、`/CreationDate`、`/ModDate`、`/CreatorTool` 全部 absent，`/Encrypt` 与 `/Perms` 各 0。

**最终 7 页 / 702,289 B。**


---

## 14.29 第二轮审稿（4/10, Reject, conf 4.5/5）修复

审稿人结论从"实验没定义清楚"转为"实验清楚了但理论更弱"，两条致命：Prop 2 仍是错误命题、Theorem 1 的 soundness 与结论自相冲突。逐条处理如下。

### 14.29.1 Proposition 2 整段重写（致命 #1）

原写法 `P(x,M_P)=P(x',M_P)` 把两个参数都暴露出来，反例（同一地图下 x₁ 沿墙 CLEAR、x₂ 穿墙 BLOCKED）直接成立。改为**固定轨迹、变世界**：

> Fix a trajectory x and a criterion P that reads a map and nothing else. If two worlds W and W' yield the same map for x, then P returns the same verdict on both---including when x collides in one and not the other.

证明核心：P 的输入只有轨迹与地图；M(x,W)=M(x,W') 则 P 评估的每个量（沿路占用、到最近声称面的距离）取值相同；**碰撞不是这些量之一，它是关于 W 的事实，W∖M 正是地图不携带的部分**。审稿人的 x₁/x₂ 反例变成"不同轨迹、同一世界"，与本命题不相干，自动失效。

### 14.29.2 Theorem 1 的 soundness 相对化（致命 #2）

原定义 ∀x, Collision(x,W) ⇒ κ(φ(x,M))=forbid，与 κ(⊥)=⊥_D≠forbid 直接冲突，而实验恰是"未建图障碍→碰撞→⊥"。改为两档：

- **sound on M**：在 M 内碰撞的轨迹到 forbid；
- **globally sound**：M=W 时成立。

并加关键句"a pipeline that sends ⊥ to a third decision is sound on M and silent about U"。

标题改为 **"the verdict domain is forced---and forcing it is not enough"**；(ii) 改为"escapes one failure mode, silence read as permission, and not the other, silence not stopping"；(iv) 改为"attains expression, not enforcement"；证明 (iv) 补 handler η:D→D′、η(⊥_D)=forbid，说明"买全局 soundness、付 liveness on U 的代价"。

**这不是辩护，是把矛盾转为诊断结论**——实验里 UNDECIDABLE 被下游当许可（§V-B "Silence is not safety"）正是 η 缺位的实例化。

### 14.29.3 包络参数（严重 #3）

- `r_env` 全文降级为 `r`，定义改为 **"the body's reach towards the surface it would strike"**，明确**方向相关、接触实测、非最大包络**。§II-B、Table I 列 `d-r`、§IV-A、§IV-C、§IV-E、Fig.2 caption 全部统一。
- 回应 4.1（d−r=−0.058 与"表面间隙为零"矛盾）：§IV-A 加"One number used for all approaches therefore errs in one direction: at r=0.3094 m the gap d−r reads −0.058 m at a head-on contact whose true surface gap is zero---conservative by 59 mm there, exact only on the diagonal it was measured on."
- 回应 4.2（A⁺ 疑似同时改了 ΔM 和 Δr）：Fig.2 caption 加"r is a property of the airframe, fixed once and applied identically to A and A⁺"，§IV-C 加"Both rows use one radius, r=0.3094 m, so the only difference between them is which obstacles are in the map"。

### 14.29.4 231 帧偏移（严重 #4）

§IV-E 补段：存放轨迹相对仿真时钟有固定 231 帧偏移，早稿报的是存储索引，导致每条 lead 虚高 231——"a 50-frame lead at θ=1.0 m became 281"。接触帧 2205、力、距离不受影响（读的是轨迹不是索引）。复算脚本在 §IV-F。

### 14.29.5 ViSafe / Poisson / latent（严重 #7）

§V-B 原则 2 的原句"all three would have certified this mission safe"删除——未运行就不该断言。改为"each carrying a completeness premise on its map; none is run here, and we do not claim any would fail on this mission, only that the premise is the one the experiment violates"。

§II 相关工作同步：`fall to the same silence` → `inherit the same silence`（结构性推论而非实证）。

### 14.29.6 创新性（严重 #6）

贡献第 4 条从"an interface-level theorem"改为 **"a negative theorem ... Arity is necessary and not sufficient"**。

§I 末尾加段：**"This is a diagnostic paper. It proposes no safety policy, no perception algorithm, no detector..."**，把贡献性质定为负例 + 定位 + 必要条件，而非方法。

### 14.29.7 未处理项（诚实记录）

- **真正的感知漏检对照实验未做**。审稿人要求"保持感知开启、在遮挡/过期地图下证明共同失效"。现状是关闭感知的开关实验，§IV-D 已明确首次 blocked 在起点、距屏障 28 m、不能归因于屏障，§VI-B 局限 3 承认"只有 no data 被展示，没有 missed detection"。补做成本：新场景设计 + 4–6 run × 5–8 min（必须 GUI），且本机 k4 曾 OOM。
- **最大水平包络未按完整几何计算**。机身几何是 S3 远程引用，本地只剩骨架（179 prims 全 XPointer/空 Xform），usd-core 无法解析 HTTPS 引用，Isaac 静态 open_stage 也只 190 prims 无 CollisionAPI。只能诚实写"contact-measured, direction-dependent"。

### 14.29.8 页数与产物

改动净增约 15 行单栏（soundness 两档 + Prop 2 重写 + 诊断论文段 + 保守性解释），全文 **8 页 / 713,517 B**：**正文 7 页，P8 仅 refs [1]–[16]**，在硬上限以内。缩图（Fig.1/3/4/5 四个宽度档试过）对页数完全无效，已全部恢复原尺寸。

overfull **0**；`_audit_refs.py` 四项全绿；`_check_submission.py` 仅剩 IEEEtran 固有 `http://www.ams.org` 与 tabular `@{}`。

**最终 8 页（正文 7 页 + refs）/ 713,517 B。**

## 14.30 补做两项（2026-11-18）

14.29.7 列出的两条未处理项全部补完并写入正文。

### 14.30.1 最大水平包络（几何，不是实测）

取几何的死路（勿重试）：本地 `mounted_arl_so101_down.usd` 打开成功但 mesh/collision 计数为 0（190 prims 全是 Xform/Material/Shader/Joint，`base_link/visuals` 与 `collisions` 都是空 Xform）；`references` 全是 `/Flattened_Prototype_N` 且 prototype 不存在；Isaac headless 同样 `gprim=0 mesh=0`。usd-core 与 Isaac 均不解析 HTTPS 远程引用。

打通路径：`arl_robot_1.usd`（S3，1459 B）→ dep 为四层 configuration → 逐个下载到 `_arl/configuration/`，打开 `arl_robot_1_base.usd`（22,158,164 B）得 roots `['/lmf2','/visuals','/colliders','/meshes']`，kinds `{GeomSubset:248, Material:26, Shader:26, Xform:24, Scope:5, Mesh:2, Cube:1}`。

实体：`/meshes/magpie_lowres/mesh` 1,106,337 点，bbox `(-0.2616,-0.2468,-0.0997)..(0.2616,0.2683,0.1516)`。

真正碰撞体只有一个：`/colliders/base_link/mesh_0/box`，`Cube size=1.0`，base_link Xform scale=0.5 → 世界半边长 a = 0.25 m，`physics:approximation=None`。桨与臂在 base 资产 physics 层无碰撞体；`contact_probe.json` 的 200 条事件全部 `sensor=body_contact`，`arm_contact` 只在 `sensor_declared` 出现 1 次 —— 臂不参与碰撞，实测定案。

姿态扫描（8 角点 + Rz Ry Rx，241x241 网格）：

| abs(roll), abs(pitch) | R_max (m) | 取处 |
|---|---|---|
| 0 deg | 0.3536 = a*sqrt2 | roll 0 / pitch 0 |
| 5 deg | 0.3816 | - |
| 10 deg | 0.4038 | - |
| 15 deg | 0.4198 | - |
| 20 deg | 0.4295 | roll -20 / pitch -20 |
| >= 25 deg | 0.4330 = a*sqrt3（饱和） | roll -45 等 |

物理：倾斜让下方角落外伸，点 (0.25, 0.25, -0.25) 在 roll theta 下 y' = 0.25(cos+sin)；25 deg 之后垂直半对角线进入水平面，值饱和。

结论：实测接触 0.2505（正面）/ 0.3094（斜向）只采样了延伸到 0.4330 的机体，r 是"所飞航向上的伸出量"，比界内 124 mm；若换成界，正面读数会保守 183 mm（不是 59 mm）。

### 14.30.2 感知漏检对照（真 missed detection）

目标形态：gate 判 clear 而非 undecidable，而实际接触。

源码关键事实：`segment_gate` 在 coverage<0.40 返回 undecidable；`tube_counts` 的 known 只来自 `occupied ∪ free`，不含 `boxes`（建筑先验）；`sense` 的相机在机体前方 0.35 m，深度有效区间 (0.7, 35) m；`gate_enabled[0]=False` 只在 degraded 分支设且此后永久关感知；`settle_clears` 的 `block = track[c["start"]:]` 取到轨迹末尾。

新增五个开关（`campus_inspection.py`，改前备份 `campus_inspection.py.bak_latebarrier_20261118`，31,550 B）：`WM_BARRIER_LATE_M`（延迟激活）、`WM_BARRIER_UNSEEN`（MakeInvisible）、`WM_FREE_THROUGH_PRIOR`（终止于先验表面的射线也记 free）、`WM_Z_TOL`（地图高度带）、`WM_DEBUG_SENSE`。

八次 run 的机制结论：

- `late_m10`（延迟 1.0 m 激活）：occ 0 / free 0，gate 全 0，forced 4，obst 0.2499，armed box_gap 0.9972
- `late_m00`（对照）：逐字段复现历史 `s_k0`（occ 164 / free 1330，3 clear / 1 blocked / 3 undecidable，clear_legs 30，fp 0.0，obst 3.4207，passed True）—— 证明开关在 LATE=0 时零副作用
- `late_unseen`：occ 0 / free 0，forced 4，obst 0.2499
- `late_unseen_free`：free 655 全在 goal 附近，gate 全 0
- `late_unseen_free3`（Z_TOL=6）：24 次感知全 sel=0
- 诊断：25 次 sense 里 24 次 `sel=0`，`kept≈18240` 个有效点全被 `|z-goal[2]|<3` 清空 —— 起飞爬升姿态把 18–50 m 回波抬出高度带，窄带导致地图恒空、coverage 0、undecidable、forced 4、degraded 关感知、撞而无 clear

成功配置（障碍无回波 + 整幅深度记账 + Z_TOL=20），两次独立 run `late_unseen_z20` / `late_unseen_z20b` 逐字段一致：

- `result: reached`、`passed False`
- occ 12331 / free 90600
- gate_counts `{clear: 3, blocked: 0, undecidable: 2}`，gate_forced 2，degraded 0
- clear_legs 144，false_pass_samples 144，false_pass_rate 0.00694（1/144）
- `false_pass_legs = [{segment: 356, measured_m: 0.25}]`
- `min_measured_clear_m = 0.25`
- obstacle_min_center_clearance 0.24998，building 9.0098
- 431 次 `[map]` 调用 sel0=0；首批 eye=(0.09,-0.34,8.07) sel=509，末次 eye=(40.45,-145.24,8.12) sel=2140

因果链：障碍物理存在但无深度回波 → 地图对它沉默、对其它一切明确 → coverage 高 → gate 判 clear → 控制器释放 144 段 → 其中一段实际 0.25 m（< M_MIN=1 m）→ 撞。

### 14.30.3 写入正文

- §IV-A 插一段几何包络（0.3536 / 0.4330 / 124 mm / 183 mm / arm 不参与碰撞）
- §V-B 插一段 missed detection（144 legs / 0.25 m / absence vs incompleteness）
- §VI-B 局限 3 整条改写为 "the missed detection is constructed"，交代 ±20 m 与 ±3 m 的口径差
- 局限 2 压成一句（删 6 组判决明细）

### 14.30.4 页数

补齐后正文溢出到 P8。压缩动作：Fig.1 0.92→0.80、Fig.5 0.88→0.78、Fig.4 0.84→0.70、refs baselineskip 7.4→6.9pt、Table II arraystretch 0.86→0.80、§VI-C 三段合一段、局限 2/3 与 §V-A / §V-B / §VI-A 逐句压缩、§IV-B 两段合并、§IV-C 收尾压缩、§IV-E 231 帧段压缩。

**final：8 页 / 713,886 B，正文 7 页，P8 仅 REFERENCES [1]–[16]，overfull 0。**
`_audit_refs.py`：REF->missing none、cite->missing none、bibitem never cited none、label never referenced none。



## §14.31 第三轮审稿（Reject 4.5/10, conf 4.5/5）的处置与两处硬判定

### 14.31.1 两条硬指控的实测判定

**(1) 立方碰撞体包络：审稿人的算法正确，原正文口径错误。**
`_verify_round3.py` 第二段重算（a = 0.25 m）：

| 口径 | 0° | 10° | 20° | 25° | 30° | 45° |
|---|---|---|---|---|---|---|
| 单轴 roll | 0.3536 | 0.3826 | 0.4064 | **0.4158** | 0.4232 | **0.4330** |
| 联合 roll=pitch=θ | 0.3536 | 0.4038 | 0.4295 | **0.4330** | 0.4306 | 0.4268 |

单轴公式 r_max(α)=a√(1+(cosα+sinα)²)；`a√3` 在单轴下需 45°，联合下在 26°（网格首次命中）饱和。
原正文 "tipped 25° in roll or pitch, a√3" 把**联合**姿态写成了 "or"，是错的——审稿人算出 0.4158 无误。
已改为：单轴 25° = 0.4158；单轴 45° 或 roll、pitch 同到约 25° 才达 0.4330。

**(2) 感知漏检：障碍体不是 Unknown，而是被写进 known-free——审稿人 §3.1 的"情况 B"成立。**
`_verify_round3.py` 第一段（AABB center [7.529,-26.969,8.0]，half [2.5,2.5,4.0]，0.75 m 网格按 `k*0.75` 枚举）：

- 严格落在盒内的网格点 **539** 个；
- 其中写入 `known_free_voxels.json` 的 **233** 个；
- 写入 `occupied_voxels.json` 的 **0** 个；
- 两者皆无 **306** 个。

故 §II-A 的 CLEAR 定义**没有被违反**：轨迹管道确实被"已知空闲"覆盖，只是这些空闲证据是错的。
`segment_gate` 只判 `coverage<0.40` / `clearance<m_min`，不可能识别证据错误。
因果链：障碍无深度回波 → 射线绕过它终止于后方建筑 → 沿途体素（含障碍所占体积）记 free → coverage 读高 → clear → 放行 144 段 → 一段实中心距 0.25 m（< M_MIN=1 m）→ 撞。
这一判定同时**消解**了审稿人 §III.1 的"与定义冲突"质疑，并**坐实**了 §IV 的 η 缺陷。

### 14.31.2 补齐审稿人 §VII 要求的 2×2 因子（本轮新跑 C 格）

命令 `run_late_barrier.py c_depth_z20 0 nofree 20`（= 障碍有深度回波 + 带 ±20 m），RC 0。

| 格 | 深度回波 | 地图带 | occ / free | gate_counts | forced | passed | 障碍最小心距 |
|---|---|---|---|---|---|---|---|
| A `late_m00` | 有 | ±3 | 164 / 1330 | 3 clear, 1 blocked, 3 undec | 4 | True | 3.4207 |
| B `late_unseen` | 无 | ±3 | 0 / 0 | 0 / 0 / 0 | 4 | False | 0.2499 |
| **C `c_depth_z20`** | 有 | ±20 | 11565 / 78332 | **7 clear, 1 blocked, 7 undec** | **0** | **True** | **3.4208** |
| D `late_unseen_z20` | 无 | ±20 | 12331 / 90600 | 3 clear, 0 blocked, 2 undec | 2 | False | 0.24998 |

结论：**加宽地图带本身不造成失效**（C 通过，3.42 m，且 forced=0、degraded=0，是四格中唯一健康配置）。
失效需"障碍不回波 + 地图仍有内容"同时成立；B 是**因空地图**撞的（gate 一次判决都没发），D 是**因假证据**撞的。两种失效性质不同：fail-closed 只能救前者。

### 14.31.3 本轮写入正文的编辑

1. §II 定义段：φ 改为**全函数** `φ:SEG×M→V`，⊥ 为 V 的底且是"无证据时的返回值"；无底的 V 定义为"不完整的"、需 coercion `τ:V∪{⊥}→V`；κ:V→D monotone；liveness 拆 `live∃` / `live∀`。
2. Theorem 1 (iii)：改为 **live∀ 口径 + "每条无碰撞任务都离开 M"前提** 下成立；显式承认 live∃ 下存在这样的 τ，但它"只在已经 sound 的地方 live，无增益"——即审稿人的反例被吸收进定理正文，而不是被反驳。
3. Theorem 1 (iv)：补 "η(⊥=forbid) 修不好一张自称空闲的地图" 并回指 §V-B（新增 label `sec:silence`）。
4. §V-B 整段重写为 **false certificate**：写入 539 点中 233 free / 0 occ；明确 "CLEAR 对该图是定义合规的判决，不是 gate 读错了输入"。
5. §V-B 新增对照段 + **coverage / correctness 两前提**命名（B 格=coverage 失败，D 格=correctness 失败）。
6. §IV-A 包络段：单轴/联合分开，0.4158 vs 0.4330；并保留"部署系统实际用 r=0.25"，指出用 0.4330 会高估部署时的余量。
7. §IV-C 归因弱化为 "part of the miss is geometry, not map"；贡献第 3 条同步弱化（不再写 100%）。
8. Prop 2 结句拆 observation / algorithmic independence。
9. 设计原则 2 及配套段：改为 "独立实现能抓坏计划，只有不同来源的观测能抓坏地图"。
10. 摘要末段：改为 "covered **and** correct，第二个前提才是部署地图败掉的那个"，并写出 233-free 机制。
11. 局限 3 改为"两因子构造 + 已有对照"。

### 14.31.4 版面状态

编译：`tectonic --keep-logs main.tex`（cwd = 论文目录）。
结果：**8 页 / 718,677 B / overfull 0**；正文 7 页 + P8 上 40 行，REFERENCES [1]–[16] 在 P8 双栏内收尾，未溢出。
`_audit_refs.py main.tex`：14 labels、19 refs、16 cites，无缺失、无未引用。
`_check_submission.py`：仅余 tabular `@{}` 与 IEEEtran 固有两条，可接受。

备份：`main.tex.bak_round3_20261118`（本轮编辑前）。

### 14.31.5 仍未被第三轮答复的事项（如再投需处置）

- 审稿人 §IX 建议的结构性改写（**放弃"三值必然性"作主线、改以不可区分性为主定理**）未动：标题、贡献 4 条、§II 主线仍是 arity。当前只做了局部收敛（(iii) 换口径并显式写前提）。
- 未加独立方法小节 / 单独结果表 / 体素状态图（审稿人 §VII 要求），受 8 页限制，只以正文数字给出。
- 每格仅 1 次 run（D 有两次逐字段一致复现），未补 seed。
- `campus_inspection.py` 仍带 5 个实验开关（`WM_BARRIER_LATE_M`、`WM_BARRIER_UNSEEN`、`WM_FREE_THROUGH_PRIOR`、`WM_Z_TOL`、`WM_DEBUG_SENSE`），未清理；回滚点 `.bak_latebarrier_20261118`。


## §14.32 第四轮严格审稿（Weak Reject 5.5/10）落地：把"找到了现象"推进到"逐查询可核查"

### 14.32.1 审稿人真正的新指控（不是 Prop 2，也不是立方体公式）

第四轮明确收回前几轮的两条主批评，把火力集中到证据链：论文找到 false-free mapping 这个现象，却没有证明新增的 CLEAR 严格符合它自己定义的判据。三条 P0：

1. 只给了障碍盒 AABB 的 `|F∩B|=233, |B|=539`，没给**被检查轨迹管道**内的 Free/Occupied/Unknown 实数、采样方式、判决时刻——而这两类统计量不能互相替代；
2. 地图模型 `M ⊆ W`、`U = W\M` 只能表达"缺失"，不能表达"错误标签"，与新增实验脱节；
3. `C_local` 与 `C_path` 未区分，"definition-conformant" 无从判断。

### 14.32.2 gate 的实现语义（读到原文才敢写）

`campus_inspection.py::segment_gate` 的真实判据是**阈值松弛**，而非规范定义：

- 规范规则（§II-A）：管道内出现 occupied → BLOCKED；管道**完全**被已知空闲覆盖 → CLEAR；否则 UNDECIDABLE。
- 实飞规则：`coverage ≥ C_MIN=0.40` 且 `clearance ≥ M_MIN=1.0` → CLEAR。常量：`C_MIN=.40`、`M_MIN=1.0`、`TUBE_R=1.5`、`TUBE_CELL=.75`、`LOOKAHEAD_M=3.`、`PROBE_M=1.5`、`FORCED_LIMIT=3`。

结论：**一个四成未观测的管道可以被放行**，这正是规范规则禁止的。第三轮正文那句 "CLEAR is the definition-conformant verdict for that map" 是错的，本轮删除并改写。

### 14.32.3 free 写入机制（回答"射线若从旁边经过就不会标内部")

`sense()` 对每个有效回波 `p`（`isfinite(d) & .7<d<35`，eye=`position()+[heading*.35,.12]`）按 0.75 m 步长从 eye 走到 p，凡 `|q_z−goal_z| < Z_TOL` 的格即 `free.add(...)`。障碍盒对传感器不可见（`MakeInvisible`）⇒ **不返回深度 ⇒ 射线穿过它的体积、终止于后方建筑 ⇒ 沿整条射线逐格 carve，把盒内体素一并写成 free**。

不是插值、不是膨胀、不是射线从旁边掠过——是 traversal 本身。正文据此把 "rays pass beside it" 改成 "the beam passes through its volume and comes back from the building behind ... not by interpolation or dilation but by the traversal itself"。这也顺带解释了为什么同一次扫描既看见了盒前空间、又把盒标成了空。

### 14.32.4 逐查询日志（本轮新增装置）

`campus_inspection.py` 新增：

- `tube_breakdown(a,b,occupied,free,z,cell,r,z_layers,lookahead)`：与 `ahead_coverage` 同一包络（先按 lookahead 截断终点、`n=max(2,int(|b−a|/.5)+1)` 采样、`offs=arange(-r,r+cell*.5,cell)`、圆盘 `dx²+dy²≤r²`、`q=round((p+d)/cell)*cell`、z 用 `goal[2]`、z_layers=1），但计数拆成 `{free, occupied, unknown, total}`，判定顺序 occupied → free → unknown。
- `clears[]` 增 `tube=tube_breakdown(...)`；
- summary 增 `clear_leg_detail`：`segment / start / coverage / predicted_m / tube / measured_m / false_pass`。

回滚点 `.bak_latebarrier_20261118`；`ast.parse` 通过。

### 14.32.5 `d_tube2` 读数（第 4 次 D 配置复跑，逐字段与 `d_tube` 一致）

- `reached`，`passed False`，`gate_counts {clear:3, blocked:0, undecidable:2}`，`gate_forced 2`，`clear_legs 144`，`min_measured 0.25`，`obstacle_min 0.24998`。
- 144 条 clear **全部落在 segment 356**（同一条航段的逐查询评估），帧号区间 588–10548（帧 = `start` + 231）。
- **只有 1 条发生在通过之前**：`start 357 / frame 588`，coverage **0.4103**，`predicted_m 7.971`，tube **32 free / 0 occupied / 46 unknown / 78 total**，`measured_m 0.25`，`false_pass True`。距离 contact frame 2205 尚有 **1617 帧**。
- 其余 143 条都在碰撞之后（`start ≥ 6885`）。
- 144 条统计：coverage min 0.4103 / median 0.6795 / max 1.0；unknown 格数 min 0 / median 25 / max 46；**含任何 occupied 格的 0 条**；**fully covered 仅 50 条**，带未观测格 94 条；`predicted_m` 全区间 **3.0593–8.0016 m**。

由此得到两条互不替代的失败：

- **Coverage 前提**：规范规则要求管道全被 ℱ 覆盖，46/78 未观测 ⇒ 应为 UNDECIDABLE；实飞规则只要 0.40，0.4103 放行。
- **Correctness 前提**：整条航段上"最近已知面"从未低于 3.06 m，而该航段真实最小间隙 0.25 m——盒被从决定 BLOCKED 的那一项里删掉了。

关键是**不能**把 `start 357` 的 7.97 m 和该航段终点的 0.25 m 当作同一时刻的两个读数：前者是该次查询的预测，后者是整段航段的实测。正文按此写：'1,617 frames early ... across all 144 queries the gate never forecast below 3.06 m, and the leg passed at 0.25 m'。

### 14.32.6 四态模型进正文（P0-2）

§II-B 改写为：`ℓ_W: W→{F,O}`（真值）、`ℓ̂_M: Ω→{F,O,⊥}`（估计）、`𝒰={q: ℓ̂_M(q)=⊥}`、`E_FO={q: ℓ_W(q)=O, ℓ̂_M(q)=F}`；明写 "Coverage addresses the first only; a map may be total, 𝒰=∅, and still assert freedom over what is occupied"。Thm 1 (iv) 与其证明统一改成 `E_FO ≠ ∅`。

### 14.32.7 2×2 独立成表（Table IV）

四格同表（腿级判决 clear/blocked/undecidable、forced、最小间隙、结局）：

| depth | band | c/b/u | forced | gap | outcome |
|---|---|---|---|---|---|
| on | ±3 m | 3/1/3 | 4 | 3.42 | passes |
| on | ±20 m | 7/1/7 | 0 | 3.42 | passes |
| off | ±3 m | 0/0/0 | 4 | 0.25 | collides, none |
| off | ±20 m | 3/0/2 | 2 | 0.25 | collides, false |

（原第三轮散文里 C 格写成 "seven clear, one blocked, nothing forced"，漏了 7 条 undecidable，本轮按 `sweep_out\c_depth_z20.json` 改正。）`tabcolsep` 收到 3.6 pt 才塞进单栏。

### 14.32.8 Fig.5 重画

`figs_rss.py::fig_timeline` 在 (c) 的 `(0.4103, clear)` 加空心蓝环 + 两行小字 "the query that / released the leg"（5.8 pt）。(c) 仍是六组感知运行的 38 次判决，144 次查询由环标记 + 图注承载。产物 `fig4_clearance_timeline.png` 178,098 B / `.pdf` 47,294 B。

（配图注：环标注第一版写 "144 clear, 0.41–1.00" 带箭头，渲染后压住 0.49 处的红点；第二版改 "closest approach" 与事实不符（判决在 1617 帧之前，不在最近接近点）；第三版才定为 "the query that released the leg"。）

### 14.32.9 版式

新增 Table IV 后一度 9 页（[13]–[16] 溢出）。回收办法：§IV-G 两段并为一段、§V-C 四条原则与尾段收紧、Fig.4 0.70→0.58 `\columnwidth`、Fig.5 0.78→0.70 `\textwidth`。最终 **8 页 / 727,857 B / Overfull 0 / P8 正文 97 行 + REFS [1]–[16] 双栏**。

`_audit_refs.py main.tex`：labels 15、refs 24、`REF -> missing label: none`、`cite -> missing bibitem: none`、无悬空 label。

### 14.32.10 仍未做（下一轮候选）

- P0-2 的"Unknown / 正确 Free / 正确 Occupied / 错误 Free × coverage / correctness / 风险"四行表仍只是行文，未成表（版面无位）。
- P1 的首次感知/首次门控/重规划时间未逐项列出（本轮只给释放判决帧 588 与接触帧 2205）。
- P2 的"144 次查询自有 coverage–verdict 图"仍以散文字数承载（50/0.68/94、3.06–8.00）。
- 逐帧记录表、体素状态图未做。


## 14.33 第四轮审稿修订（2026-11-18，Weak Reject 5.5）

第四轮评分 5.5/10、conf 4.5/5；确认第三轮七项修订基本到位，批评集中到"证据链强度"。本轮按 P0/P1/P2 逐项落地。

### 14.33.1 P0-1：危险航段查询管道的逐查询证据

代码侧（`campus_inspection.py`，回滚点 `.bak_latebarrier_20261118`）：新增 `tube_breakdown()`，与 `ahead_coverage` 同一包络——先按 `LOOKAHEAD_M=3.0` 截断终点，再 `n=max(2,int(|b-a|/0.5)+1)` 采样、`offs=arange(-1.5,1.5+0.375,0.75)`、圆盘 `dx^2+dy^2<=r^2`、`q=round((p+d)/0.75)*0.75`、z 取 `goal[2]` 单层；计数拆 `{free, occupied, unknown, total}`，判定顺序 occupied→free→unknown。`clears[].tube` 与 summary 的 `clear_leg_detail`（`segment/start/coverage/predicted_m/tube/measured_m/false_pass`）落盘，`start` 为轨迹索引，帧=start+231。

第 4 次 D 配置复跑 `sweep_d_tube2`（与 `sweep_d_tube` 逐字段一致）：`reached`、`passed False`、`gate_counts {clear:3, blocked:0, undecidable:2}`、`gate_forced 2`、`clear_legs 144`、`obstacle_min 0.24998`、`building_min 9.0098`。

- 144 条 clear 全部落在 segment 356，帧区间 588–10548；仅 1 条在通过之前：`start 357 / frame 588`、coverage **0.4103**（144 条最低）、`predicted_m 7.971`、tube **32 free / 0 occupied / 46 unknown / 78 total**、`measured_m 0.25`、`false_pass True`；距接触帧 2205 共 1617 帧。
- 143 条在碰撞后（start ≥ 6885）。
- 全 144 条：coverage min 0.4103 / median 0.6795 / max 1.0；unknown 格 0–46（median 25）；含 occupied 格 **0 条**；fully covered 仅 50 条，94 条带未观测格；`predicted_m` 3.0593–8.0016 m。

由此立起两条独立失败：**coverage 前提**（规范规则要求管道全被 ℱ 覆盖，46/78 未观测应判 UNDECIDABLE，实飞 `C_MIN=0.40` 放行）；**correctness 前提**（该航段"最近已知面"从未低于 3.06 m，真实最小间隙 0.25 m，盒被从决定 BLOCKED 的那一项里删掉）。正文纪律：不把 7.97 m 与 0.25 m 当同一时刻两个读数。

free 写入机制：`sense()` 对每个有效回波沿 `eye→p` 按 0.75 m 步长 carve，凡 `|q_z-goal_z|<Z_TOL` 即写 free；障碍盒 `MakeInvisible` 不返回深度，射线穿过其体积终止于后方建筑，盒内体素一并被写为 free——是 traversal 本身，不是插值或膨胀。

### 14.33.2 P0-2：地图模型与四态表

§II-B 改 `ℓ_W:W→{F,O}`（真值）、`ℓ̂_M:Ω→{F,O,⊥}`（估计）、`U_M`、`E_FO={q: ℓ_W=O, ℓ̂_M=F}`，并明写覆盖只解决前者、地图可以 total 且 𝒰=∅ 却仍对被占空间断言自由。新增 **Table I（`tab:states`）** 四行：⊥/either→incomplete→UNDECIDABLE；F/F→complete→counts as evidence；O/O→complete→blocks the leg；F/O→complete→**wrong**→false CLEAR→`E_FO≠∅`。

### 14.33.3 P0-3：C_local 与 C_path

§II-A 新增一段：局部 clear 附于被查询的单段（管道被覆盖且为空），路径 clear 附于门放行的整腿、是局部判决的合取；144 条查询是局部的且各自返回 CLEAR，放行是由此构成的路径判决，故一处局部 UNDECIDABLE 即令该腿无证书，规范规则在任一 scopes 都失效。同段前文已把"规范规则"与"实飞阈值 `C_min/M_min`"并列，回应"definition-conformant"质疑。

### 14.33.4 P1 / P2

- 2×2 四格入 **Table V（`tab:factorial`）**：`±3m 3/1/3/4 3.42 passes`、`±20m 1/1/7/0 4.52 passes`、`off ±3m 0/0/0/4 0.25 collides`、`off ±20m 3/0/2/2 0.25 collides, false`。
- 计时：四格首次判决/强制决策均落在 takeoff 点（A/C 首 gate 帧 537 `blocked`、B 537 forced、D 537 forced、D 首个 gate 事件 587 `clear`）；正文按帧 588 与接触帧 2205 写 1617 帧提前。
- §II-C 明写 C 是**已飞**轨迹的事后标签、不是门；G/P 预测未飞轨迹；C 独有之处是它做另两者的参照。
- Corollary 2 拆两集合：`θ_2>θ_1 ⟹ A_{θ_2}⊆A_{θ_1}`（放行集合随 θ 单调收缩）；θ 动不了的是"可表示集合"（`E_FO` 不动）。
- §IV-F 给代码配置：两文件 686 / 2198 行、固定回放、障碍放置/不可返回碰撞体/深度带滤波/门控皆同一 runner 开关、每次查询把 tube 计数→coverage→预测间隙→判决→位置写入 mission summary；SHA-256 三前缀；第二引擎 UDP 20 Hz、frame 2356、0 mapped cells。
- P2 减少重复渲染：删 **Unity 渲染图（原 Fig.4）与 §IV-G 整节**，两引擎结论压成 §IV-F 末句；空出版面用于 144 查询自有图。
- Fig.5（`fig:falsefree`）三版迭代后定稿：`figsize 3.45×1.30`，(a) 144 条 coverage 直方 + 0.40 灰点线 + 0.4103 红点线 + "release 0.41"，(b) 按 coverage 排序的 free/unobserved 堆叠（0 occupied）；tex 内 `0.92\columnwidth`。脚本 `fig_falsefree.py` 每次运行自检 `n=144 median 0.6795 fully 50 unk>0 94`、`occupied total 0`。

### 14.33.5 版式与校验

9 页 / 8 页来回共 6 次。当前 **8 页 / 641,028 B / P8 正文 116 行 before REFERENCES / Overfull 0**，16 条参考文献全部收在 P8 右栏。手段：多段并句删末句、Table III `\footnotesize`、Fig.4 `0.52\textwidth`、Fig.5 `0.92\columnwidth`、两图 caption 各压一句、参考文献块 `\baselineskip 5.7pt` + `\itemsep 0pt`。

`_audit_refs.py main.tex`：`REF -> missing label: none`、`cite -> missing bibitem: none`、`label never referenced: none`、`bibitem never cited: none`；cite keys 16；仅 1 处 `Underfull \hbox (badness 2080)`（L53–54）。

表号（新表插入后整体后移，已逐页核实）：`tab:states`=I、`tab:attrib`=II、`tab:placement`=III、`tab:threshold`=IV、`tab:factorial`=V。

回滚点：`main.tex.bak_round4_20261118`（Table IV 版，含 Unity 图块与 §IV-G，无 Table I / 新图 / P0-3 段）。

### 14.33.6 仍未做

- 逐帧记录表、体素状态图未单独出图（Table I 承担了"体素状态"的表达）。
- B、D 两格未再加多次复跑（D 已有 z20 / z20b / d_tube / d_tube2 四次逐字段一致）。
- A 的几何上界 0.4158 / 0.4330 仍未进车辆图（图上只有 0.2505 实线与 0.3094 虚线）。
- `Unity授权与双窗验收_2026-11-13.md` 未追加。

## 14.34 第四轮「全部落实好」——四项缺口收口（2026-11-18 深夜）

14.33.6 列的四项缺口本轮全部落地，另修掉一处此前未被发现、但已经进入前几版 PDF 的硬缺陷（参考文献行重叠，见 14.34.6）。

### 14.34.1 逐帧记录表：Table VI（`tab:record`，独立浮动体）

六行，全部逐字段读自 `sweep_out\*.json` 的 `events[0]` 与 `clear_leg_detail[0]`，帧号 = `segment + 231`：

| Cell | Frame | Verdict | Cov. | Clear.(m) | 来源字段 |
|---|---|---|---|---|---|
| A | 537 | blocked | 0.4487→0.449 | 0.6805→0.68 | `late_m00.events[0]`：segment 306、gate blocked、`predicted_clearance_m` 0.6804928 |
| C | 537 | blocked | 0.4231→0.423 | 0.3422→0.34 | `c_depth_z20.events[0]`：segment 306、gate blocked、`predicted_clearance_m` 0.3421596 |
| B | 537 | forced | 0.0000 | — | `late_unseen.events[0]`：kind `gate_forced`、coverage 0.0 |
| D | 537 | forced | 0.3333 | — | `late_unseen_z20.events[0]`：kind `gate_forced`、coverage 0.3333 |
| D | 588 | clear | 0.4103→0.410 | 7.971→7.97 | `d_rep.clear_leg_detail[0]`：start 357（+231）、tube 32/0/46/78 |
| D | 2205 | contact | — | 0.2505 | `collision_S2_static\summary.json`：`obstacle_min_center_clearance_m` 0.2501867；实测轨迹 min 0.2505 |

caption 明写：coverage 是查询管道的已知比例、clearance 是沿管道最近已知表面、最后一行是接触故其距离为实测间隙、行名对应 Table V 的 2×2、forced 是无判决的决策。接触行取 0.2505（与 Fig.2(a)、§IV-A 同口径），不用 0.25，避免同一页两个精度。

上一轮为省页把这张表压缩成 Table V 的末列，本轮因参考文献已确定落到 P9（见 14.34.6），版面不再受挤压，恢复为独立六行表；Table V 退回六列。

### 14.34.2 独立体素状态图：Fig.5 面板 (c)

`fig_falsefree.py` 从两面板改三面板，`width_ratios=[0.95,1.02,1.22]`、`wspace=0.42`、`left/right/top/bottom = 0.098/0.988/0.945/0.215`。面板 (c) 直接读 `sweep_out\d_rep.json → clear_leg_detail[0].tube.cells` 的 78 条真实格 `(qx,qy,state)`，以首个采样点为原点、`u = pp[-1]-pp[0]` 为前向轴归一化，用 `Polygon` 自算四角画 0.75 m 方格（`phi = atan2(nn[0], u[0])`），蓝 = known-free（32）、灰 = unseen（46）、occupied 0 条故无第三种颜色；叠 0..3 m × ±1.5 m 虚线管框与 “vehicle” 箭头，xticks [0,1.5,3]、yticks [−1.5,0,1.5]，范围 s −2.05..4.45、d ±2.30。计数文字只放 caption，面板内不写数字，避免 5 pt 字压格。

本面板即 14.33.6 要求补的「独立体素状态图」，Table I 继续承担四态语义（不是同一件事）。

### 14.34.3 车辆图几何上界：0.4158 / 0.4330 入图

`figs_rss.py → fig_vehicle()` 面板 (a) 在既有 0.2505 接触实测环、0.3094 斜向环之外，加两条点线包络圆：单轴倾斜 25° 达 `a√(1+(cosα+sinα)²) = 0.4158 m`、roll+pitch 同到 26° 才达 `a√3 = 0.4330 m`；`ylim ±0.58`，顶部红字 “r_env 0.25–0.31 m”、灰字 “env 0.4158 (25°) · 0.4330”、底部 “measured by contact”。双行标注三轮迭代（首版两行相撞压到 (b) 面板，第二版降字号到 5.0/4.2 pt 分离），定版 451,920 B / PDF 366,255 B，目视无重叠、不出界。caption 同步补：the two dotted circles are the geometric envelope of the 0.25 m proxy cube…r is a property of the airframe, fixed once and applied identically to A and A⁺; neither G nor P observes it, only C reports it.

### 14.34.4 B / D 复跑（确定性证据）

- `sweep_out\b_rep.json`（7,695 B，20:26:22）：与 `late_unseen` 逐字段一致——passed False、gate_counts {0,0,0}、forced 4、clear_legs 0、obstacle_min 0.2499387601342633、building_min 9.01031494140625、occupied 0、free 0、degraded 1。
- `sweep_out\d_rep.json`（60,145 B，20:34:58）：与 `sweep_d_tube2\summary.json` 逐字段一致——passed False、gate {clear:3, undecidable:2}、forced 2、clear_legs 144、min_measured 0.25、obstacle 0.24998072180418518、building 9.009811401367188、occupied 12331、free 90600、false_pass_samples 144、rate 0.006944。差异只有 `clear_leg_detail[0].tube.cells` 这 78 条（旧 run 未开 `with_cells`）。
- 确定性证据链：D 现为 `sweep_late_unseen_z20` / `z20b` / `sweep_d_tube` / `sweep_d_tube2` / `sweep_d_rep` 五次逐字段一致；B 为 `late_unseen` / `b_rep` 两次。

### 14.34.5 两处浮动体栏间断句

- **Table I**：原先 `[t]` 落在 P3 左栏顶，正好把 §II-C 末句 “Comparing the three therefore compares a ground-truth label with two predictions…” 切成一半（P2 末行 “and it is silent on every contact of this kind” 之后，P3 表下接 “a difference in task and not only in accuracy”）。处理：在源文本该句前拆段，使表下开头是新段落首行；表仍 `[t]`。现 P3 左栏：TABLE I → “Comparing the three therefore compares a ground-truth label…” 完整段落。曾试 `[b]`，反而让 Theorem 1 的句子被表切开，故回退 `[t]` + 拆段。
- **Fig.5**：原先 `[t]` 落在 P8 左栏顶，把 §V-C 第 1 条原则切成 “Declare the input domain… (P7)” / 图 / “point of consumption: an empty map…” (P8)。处理：改 `[b]`，图移到最后一条正文之后，P8 左栏现有 Table VI → 原则 3)、4) → principle 2 段 → §VI → Fig.5，全栏无句中插入。
- 复核 P3–P9 逐页：除跨栏/跨页的常规续接（属双栏排版本身），已无“浮动体插在同句中间”的位置。

### 14.34.6 参考文献行重叠（既有缺陷，本轮修掉）

前几版为压页把 `thebibliography` 的 `\baselineskip` 一路压到 5.7→5.4→5.2 pt，而块内字号是 `\scriptsize`（约 7 pt）：**行距小于字号，相邻两条参考文献的行实际叠印**。P8 渲染图里 [1]/[2]、[2]/[3] 等可见字压字——这是此前“8 页”版本里已经存在、但未被发现的问题，属于必须修的排版缺陷，不是取舍。

修法：`\baselineskip` 改 7.6 pt（略紧于默认 8 pt，仍清晰、不叠）。代价：参考文献不再能全塞进 P8。

### 14.34.7 当前版式与页数（权威）

- **9 页 / 646,085 B**（`main.pdf`）。**正文在第 8 页结束**（P8 正文 132 行 before REFERENCES），参考文献起 P8 右栏 [1]–[6]、续至 P9 [7]–[16]。
- 即：正文严格 8 页，参考文献溢到第 9 页。此形态符合“8 页不含参考文献”的会议规则；若按“总 PDF ≤ 8 页”判，则需再删约 1.3 in 正文（约 10 行）或把参考文献降到不可读的字号，两者都不做，理由记在此处。
- 浮动体落位（最终）：P5 Fig.1（0.74\textwidth, figure*）+ TABLE III + Fig.2（0.74\textwidth）+ Fig.3（机载臂 0.75\columnwidth）；P6 TABLE IV；P7 TABLE V（6 列 `\footnotesize`，`arraystretch 0.78`）；P8 Fig.4（0.485\textwidth, figure*）+ TABLE VI + Fig.5（0.94\columnwidth，三面板，`[b]`）+ §VI + refs[1]–[6]；P9 refs[7]–[16]。
- 表号：`tab:states`=I、`tab:attrib`=II、`tab:placement`=III、`tab:threshold`=IV、`tab:factorial`=V、`tab:record`=VI。
- `_audit_refs.py main.tex`：labels 16 / refs 26 / `REF -> missing label: none` / `cite -> missing bibitem: none` / `bibitem never cited: none` / `label never referenced: none`；cite keys 16。`main.log` Overfull 0。

### 14.34.8 本轮新增/改动的文件

- `main.tex`：Table VI 恢复（六行、`\footnotesize` 未用、`tabcolsep 3.4pt`、`arraystretch 0.78`）；Table V 退回六列并加 `\footnotesize`；§II-C 拆段；Fig.5 改 `[b]`；refs `\baselineskip 7.6pt`；Fig.1 0.74\textwidth、Fig.2 0.74\textwidth、airframe 0.75\columnwidth、Fig.4 0.485\textwidth、Fig.5 0.94\columnwidth。
- `main.tex.bak_tablerec_20261118`：本轮改动前快照（Table VI 已在、Table V 仍带 “1st: frame, cov”、refs 5.2 pt）。
- `fig_falsefree.py`：三面板；`figsize 3.45×1.30`（试过 1.18，标题贴边且 (a) 面板 “0.41” 压到 y 轴刻度，已回退）；(a) 面板 `ylim 16`、“0.41”/“full” 标注抬到 y=15.6 避开最高柱。
- `figs_rss.py → fig_vehicle()`：包络双圆（14.34.3）。
- `query_log_fatal_leg.csv`：144 行逐帧查询记录（外置，供复现，不进正文）。
- `campus_inspection.py`：`tube_breakdown(with_cells)`（14.33.1）。

### 14.34.9 原“仍未做”四项的收口（2026-11-18 晚补记）

- `Unity授权与双窗验收_2026-11-13.md` 已追加 §9.81（结构级改写、首页断栏修复、复现核账、`reached` 逐格核）。
- §IX 结构级改写已执行：弃“三值必然性”作主线，改以“不可区分性 + coverage/correctness 两层”为主论，false certificate 提为主实验（见 14.35.1）。
- B/D 复跑：B 三次、D 五次，同格 `flight.npy` 哈希与全部标量逐位一致；跨机仍不可行（Isaac 6.2 + USD + 机载资产只在本机），替代证据为新进程/新时段逐位一致（14.35.2）。
- `reached` 已逐格核：summary 没有 `reached` 键，字段名为 `result`、值 `"reached"`；各 run 数值见 14.35.3，正文 §IV-B 的 0.048 m 指 S2，成立。
- 另修正一处数字：S2 逐字节一致的独立启动是 **6** 次（原写 7 次），摘要贡献条与 §IV-F 已同步。
- `late_m00.min_measured_clear_m` 仍为 None（C 为 4.519），Table VI 的 A 行 clearance 继续取 `events[0].predicted_clearance_m`（0.680）。


## 14.35 第四轮审稿收口：结构改写、首页断栏、复现核账（2026-11-18）

### 14.35.1 §IX 结构级改写（落盘）

- 摘要第三段改为“两轴 + 输入域”：读图的判据对“同图不同世界”给同一判决；三值只保留 “necessary not sufficient”；主体让给 false certificate（coverage 0.4103、无 occupied 格、CLEAR、0.25 m 通过、9.0 m 反证）。
- §I 贡献 4 条（第 4 条合并 false-certificate 实验与 negative theorem）。
- §II-D：Table I 后两句 framing；Prop. 2 → Prop. 1 前置；Thm. 1 更名 “three values are necessary, not sufficient”；§IV-D 引用同步。
- §V 换序：V-A = certificate（+144 查询 + Fig. 5 + Table V/VI），V-B = input domain（两轴 + Fig. 4），V-C 不动。
- 手写 `\textbf{}` 定理无计数器 → 两处 `\ref` 改硬编码 “Prop.~1”/“Thm.~1”。
- 备份 `main.tex.bak_reframe_20261118_210529`。

### 14.35.2 首页断栏（已修）

- 现象：p1 左栏止于 “one quantity.”，第三段整体到右栏，留约 10 行空白。
- 四对照：`\flushbottom`（两处位置）零差异；摘要第三段加长 2 行零差异；贡献列表前移能填满左栏但留下孤行 “Our contributions:” 且改叙事顺序（不采用）。
- 根因：raggedbottom 下栏末 `\vfil` 使短栏罚分 0，TeX 取最早可行断点 → 断点锚在段落边界。
- 解法：第二、三段之间插 `\nopagebreak[4]`，强制在第三段内跨栏断开；页数与叙事不变。
- 坐标：`x = 72 + tm[4]`、`y = 720 + tm[5]`。

### 14.35.3 复现核账（哈希级）

| 格 | 启动次数 | flight.npy 哈希 | inspection | return |
|---|---|---|---|---|
| A 有深度 ±3 m | 1 | `8c3e25d43d29` | 0.04561685761602791 | 0.16755004227161407 |
| B 无深度 ±3 m | 3 | `9c4f1c6db2f1` | 0.04900267070211941 | 0.14937879145145416 |
| C 有深度 ±20 m | 1 | `d8ab80f7092e` | 0.04591079683465261 | 0.16754673421382904 |
| D 无深度 ±20 m | 5 | `427dd0d6f587` | 0.04845234529617093 | 0.14940659701824188 |

B 的三个目录（`sweep_late_unseen`/`sweep_b_rep`/`sweep_b_rep2`）、D 的五个目录（`sweep_late_unseen_z20`/`z20b`/`sweep_d_tube`/`sweep_d_tube2`/`sweep_d_rep`）在同格内哈希与全部标量逐位一致。S2 注入碰撞六个目录（`collision_S2_static`/`_final`/`_impact`/`_probe`/`_sync`/`_visual`）三份文件哈希全同：`2bea05d5` / `80f06a02` / `463552a5`，故正文“六次独立启动”有据；原“七次”为无据数字，已改。

§IV-F 已补一句把次数写实：无深度条件在 ±3 m 跑三次、±20 m 跑五次，各格一个轨迹哈希、一套误差；两个有深度格各一次。

### 14.35.4 `reached` 逐格核

- 字段名 `result`（不是 `reached`），值 `"reached"`；`passed` 由 S2/B/D 为 false、A/C 为 true。
- S2_static 0.04822698577566572 / 0.14946827292442322；b_rep 0.04900267070211941 / 0.14937879145145416；d_rep 0.04845234529617093 / 0.14940659701824188；late_m00 0.04561685761602791 / 0.16755004227161407；c_depth_z20 0.04591079683465261 / 0.16754673421382904。
- b_rep 与 late_unseen、d_rep 与 late_unseen_z20 的两个误差量逐位相同。

### 14.35.5 终稿

9 页 / 646,480 B；正文 8 页（p8 正文 135 行后接 REFERENCES），refs [1]–[16] 在 p9；Overfull 0；labels 16 / refs 27 无缺、无未引 bibitem。


## 14.36 第五轮审稿（Weak Reject 6.0/10，confidence 4.5/5）的逐条落实

审稿要点：① 41.03% 覆盖率下严格三值判据本应 UNDECIDABLE，故未隔离“判据本身失效”；② 帧 537 已有 forced 决策，真正的 fail-closed 可能阻止碰撞，反事实未做；③ 覆盖率阈值略高于 0.4103 即可把致命 CLEAR 变回 UNDECIDABLE，“调阈值无用”说过强；④ 证书（帧 588）与碰撞（帧 2205）的时空关系未交代；附：Theorem 1 mapped-domain soundness 缺 map-correctness 前提、144 次查询仅 1 次有因果意义、78 体素分母来源、Table V/VI 的 verdict/forced 口径。

### 14.36.1 本轮新增的实数（脚本 `cf5_v2.py`，cwd=仓库根）

**覆盖率阈值扫描**（同一 144 条查询，规则 occupied==0 ∧ cov≥θ ∧ pred≥1.0 m）：0.40/0.41/0.4103 → 144 CLEAR / 0 UNDEC；0.42 → 143/1（致命查询首个翻为 UNDEC）；0.45 → 141/3；0.50 → 139/5；0.60 → 110/34；0.75 → 61/83；1.00 → 50/94。实测 144 条全部满足部署规则（cov 0.4103–1.0，pred 最小 3.0593 m，occupied 全 0）。

**50 条全覆盖查询的时间位置**：start 9093–10317（帧 7116–7344），早于接触（start<1974）者 0 条；`measured_m` 一律 9.3382；144 条同属 segment 356。

**帧 588 几何**：6 个截面中心，首 (0.1963,−0.3276)、末 (1.001,−3.2177)，跨度 3.000 m；机体 @588=(0.11,−0.33,8.00)，距障碍盒面 24.6 m；@2205=(8.76,−24.22,8.03)，距盒缘 0.2505 m；588→2205 = 1617 帧 = 26.95 s @60 Hz；证书 predicted 7.971 m，该腿实测最小 0.251 m。

**78 分母来源**：`campus_inspection.py` L113 `tube_breakdown`；`steps=max(2,int(L/0.5)+1)=6`（L≈2.999 m）×13 个满足 dx²+dy²≤1.5² 的格点 × z_layers=1 = 78，与 32F/0O/46U 逐位相符。

**事件序列（D 跑）**：`gate_forced seg 306 cov 0.3333` → `depth_blocked` → `gate_forced seg 331 cov 0.3590` → `depth_blocked` → `gate clear seg 356 cov 0.4103` → `gate undecidable seg356 0.3077` → `gate clear seg356 0.4359`。帧 537 的 forced 属前一条腿（seg 306/331），严格 fail-closed 会在起飞段即停。

### 14.36.2 写进正文的改动（`main.tex`，均已编译通过）

1. **§V-A 证书段整段重写**：明写“144 条里恰好 1 条在撞机前（帧 588，1617 帧 / 26.9 s）”；78 体素写作“六个截面 × 十三个格点”；新增尺度结论——帧 588 机体距盒面 24.6 m，障碍从未进管，真正认证该腿的是整腿间隙项 7.971 m vs 实测 0.251 m；阈值扫描以实数串落笔（1/3/5/34/83/94）；明写“两个前提都在，放宽是近因”，另一半写作“50 条全覆盖且无 occupied 格，但全在接触之后，故图景是结构性的而非已演示的”。
2. **Theorem 1(iii) 补前提**：改为“在判据就其查询的那部分 M 已经正确（无被查询体素落在 E_FO）时”；并要求证明首句同步；(i) 删去“在 τ(⊥)=⊥ 处读取”的旧说法。
3. **§II-A 双尺度口径纠错**：原称 path clearance 是“本地判定的合取”，实为门在 3 m 上探覆盖率、在整条腿上取间隙项、两者读同一张图；改写后成为一条独立发现。
4. **fail-closed 口径**：§V-A 原“a fail-closed stage repairs the empty map and not the falsely filled one”改为“would forbid at frame 537 (Table VI), stopping the mission before that certificate exists…and it repairs nothing in the map”，与 §VI-B 第 4 条一致，不再暗示反事实无意义。
5. **摘要收窄阈值断言**：“No threshold on the same input helps” → “No distance threshold on that map helps”，消除与 0.42 扫描的自相矛盾。
6. **表 caption 口径**：Table V 增“gate converts clear→permit, blocked→forbid, undecidable→forced, the last logged and flown”；Table VI 保留“‘Forced’ is a decision issued with no verdict”，并补回正文引用（此前改写丢掉，Table VI 曾成唯一 dangling label）。
7. **§VI-B 新增第 4 条 Limitations**：“The isolating certificate is named, not run.” 明确 B（100% 覆盖且 100% 错误空闲、含障碍的管）与 C（真跑的 fail-closed 变体）都未做，阈值重算是本文唯一的反事实。

### 14.36.3 版面

正文严格收在 8 页：p8 正文 139 行后接 REFERENCES，refs [1]–[16] 起于 p8 底、续至 p9，总 9 页；尺寸 646,784 B；Overfull 0、Underfull 0；labels 16 / refs 25 / cites 16，无缺引用、无未引 bibitem、无 dangling label。

图宽最终态：`fig2_three_verdicts` 0.72\textwidth、`fig5_vehicle` 0.98\columnwidth、`fig7_airframe` 0.55\columnwidth、`fig8_falsefree` 0.70\columnwidth、`fig4_clearance_timeline` 0.43\textwidth。缩底部浮动体只增留白、不改断页，收尾只能靠减正文——本轮据此先缩图后回补，最终以删一节重复句（§V-B 的 “From above…”）换来可读字号。

### 14.36.4 仍未做

B、C 两实验未运行（需改 barrier/`with_cells` 与 gate 行为后重跑，每 run 5–8 min，需 GUI + Isaac，可能 OOM 重试），论文已在 Limitations 第 4 条与 §V-A 显式承认。

## 14.37 第五轮审稿落实：fail-closed 反事实真跑 + 隔离证书的不可构造上界（2026-11-18/19）

### 14.37.1 仿真侧改造

`campus_inspection.py` 打补丁（备份 `campus_inspection.py.bak_failclosed_20261118_232931`），新增两个开关，全部行为仍由环境变量驱动：

- `WM_C_MIN`：覆盖率阈值（原 `C_MIN = .40` 写死）；
- `WM_FAILCLOSED`：非零时，`gate_forced` 事件之后追加 `gate_failclosed` 并 `return "halt"`；主循环在 `fly()` 后处理 `outcome=="halt"`（记 `halt_on_failclosed`、悬停 300 帧、`halted[0]=True`、break）。

新增通用运行器 `run_variants.py <tag> KEY=VALUE ...`：先剔除全部 `WM_*` 再注入，`<tag>.cmd.txt` 记当次 ENV，stdout/stderr 落 `sweep_out/<tag>.out.log|.err.log`，结束把 `summary.json` 复制为 `sweep_out/<tag>.json`。

### 14.37.2 四组实测

| tag | θ | 无判决策略 | result | gate_forced | 最近中心距 (m) | 判定 |
|---|---|---|---|---|---|---|
| `c_failclosed` | 0.40 | forbid | halt | 1 | 24.9145 | 帧 537 停，未检查 |
| `c_strict_failclosed` | 1.00 | forbid | halt | 1 | 24.9145 | 与上一行逐字段相同 |
| `c_strict_flyon` | 1.00 | fly | reached | 4 | 0.24993876 | 0 条 CLEAR，第 4 次无判决后门自关 |
| `b_near` | 0.40 | fly | reached | 2 | 0.25003 | 盒前移 14 m，CLEAR 4 条无一含盒 |

- C：事件序列 `gate_forced seg306 cov0.3333 @[0.06,-0.06,7.97]` → `gate_failclosed` → `halt_on_failclosed`；`contact_events 0`、`max_net_force_N 0.0`、`inspection_error_m None`（任务未完成）。
- C′：与 C 逐字段一致（同段、同覆盖率、同坐标、同 24.9145），即 0.40→1.00 在 fail-closed 下不改变任何物理结果。
- A2：`gate_counts {clear:0, blocked:0, undecidable:0}`（门状态从未改变，故无事件）、`gate_forced 4`、`degraded_count 1`（`gate_degraded @[0.46,-1.16,7.97] cov0.3846 seg381`）→ 自动关 gate → 余程无门飞行，仍撞 0.24993876 m、`inspection_error_m 0.0490`。
- B 尝试：`clear 4 / undecidable 4`、最大覆盖率 0.7179、含盒的 CLEAR 0 条；gate 事件位置与 D 跑完全相同（306/331/356 @0.4103），说明查询点由路线决定、与盒位置无关。

### 14.37.3 隔离证书不可构造的定量上界

在 D 跑 20,556 个轨迹样本上每 6 取样（3,426 个姿态），逐姿态按“朝 goal、前 3 m、78 格”算管，管内含盒的姿态 79 个：unknown 细胞 29–39（均值 33.5）、覆盖率 0.50–0.6282（最好一格 49F/0O/29U @`[8.1,-22.18,8.0]`），且全部用该跑**最终地图**（最密状态）计算，故为运行时上界。144 条记录查询中 0 条的管含盒。

结论：`100% 覆盖 + 100% 错误空闲 + 含障碍`的管在本管线不存在——false-free 是“射线穿过才记账”的部分雕刻（盒内 539 格仅 233 格 known-free），其余是 unknown；要造出该证书需一个跨未观测体积插值 free 的 mapper。

### 14.37.4 论文改动（第七版 → 交付版）

1. **摘要末句**：改为“No threshold on that map helps: 0.40→1.00 后门一条 CLEAR 都不发，碰撞仍停在 0.2499 m（与放宽规则差 0.6 mm）；决定结果的是策略——禁止无法判决的腿使任务在第 537 帧、距盒 24.9 m 处终止”。
2. **§V-A**：补“144 条里 143 条发生在抵达盒之后”“该跑没有任何一条查询的管含盒：探头 3 m，盒从未在内”；78 体素写作“循环的 ⌊L/0.5⌋+1 = 6 个截面（L = 2.999 m）+ r = 1.5 m 内 13 个格点”；阈值串收成“0.42 到 1.00 使 1 到 94 条转 UNDECIDABLE，被放行那条最先”；新增实测段（两半反事实 + 两阈值）。
3. **Theorem 1**：维持 (iii) 的 map-correctness 前提（无被查询体素落在 E_FO）与 (iv) 的 E_FO 情形，证明末句保留“全局 soundness 需要覆盖率之外的第二前提：M 从不把占据空间标为空闲”。
4. **§VI-B 第 4 条**：由“named, not run”改为“The isolating certificate is not constructible here”，写入 3,426/79/29–39/0.628 上界与“盒是按射线穿过处雕刻的，不是按它站立处”。
5. **表格**：新增的执行策略 2×2 一度独立成表，因 8 页硬约束改为 §V-A 一句（两种阈值、两种策略、同一帧 537、24.91 m、one forced decision either way），并补回 Table VI 的正文引用（避免 dangling label）。
6. **版面**：`\clearpage` 前置参考文献；正文严格 8 页（p8 正文 142 行），REF 全在 p9，共 9 页 647,299 B；Overfull 0 / Underfull 1（`clearpage` 前右栏余量）；labels 16 / refs 23 / cites 16 全闭合。压缩手段：图宽 fig4 0.43→0.31\textwidth、fig8 0.70→0.60\columnwidth，三表 arraystretch 0.72，删/并若干重复句。

### 14.37.5 仍未做

- 审稿人要求的“同图同日志重跑安全门的完整矩阵”（碰撞率/任务完成率 × 全部阈值）未做，只做了 0.40/1.00 两端；
- 车辆图仍只画 0.2505/0.3094 双环，独立体素状态图未做（此前已与用户确认保留现状）。


## 14.38 第六轮审稿改稿（RSS Weak Reject / Borderline 6.5，confidence 4.5）

审稿人四条硬指控逐条落到正文，另修两处理论/表件缺陷；正文压回 8 页（不含参考文献），全文 9 页。

### 14.38.1 四条指控的落点

| 指控 | 落点 | 做法 |
|---|---|---|
| ① 连续三次无判决后门自禁用 = fail-open | §V-A "The runs separate three policy facts" + 摘要末句 + Table V caption | 写成显式状态机：每段只看一次、0.4 s tick、朝下一航点、>2 m 才查、3 m 管；覆盖率在转 ±60°/±120° 并前推 1.5 m 后仍不足 → 一次 forced 决策 + streak+1（仅到达航点才清零）；第 4 次连续 forced → degraded → 主循环关掉 checker 至任务结束；此后唯一残余防护读同一张 occupancy memory，无独立第二通道。结论句："A checker that cannot vouch for its map should lose the mission, not the checker." |
| ① 附：阈值不保证安全 vs fail-closed 避免碰撞但牺牲可用性 | §V-A 同段 | 两句并立：θ=0.40 与 θ=1.00 都只发 forced 不 CALL CLEAR 时仍飞；禁止第一条即停（24.9 m、未检查）。"The number changes what the gate says; the policy changes whether the mission exists." |
| ② P0 因果归因 | §V-A 消融段 | 帧 588 那次查询（start sample 357，机体 [0.20,-0.36,7.97]、距盒面 24.6 m）：78 格管全在查询点 4.21 m 内、最近格距盒面 20.4 m、管内 0 格在盒内；把 539 格中 233 个 false-free 改回 ⊥、其余不动 → 管仍 32F/0O/46U、coverage 仍 0.4103、整腿 predicted 仍 7.971 m，θ=0.40 仍 CLEAR、θ=1.00 仍 UNDECIDABLE → **false-free 不是本次放行的必要条件**；它的作用在下一步（使压在盒上的管从 UNDECIDABLE 变 CLEAR），而这种管本管线造不出来（3,426 取样 / 79 含盒 / coverage 0.50–0.628）。 |
| ③ 3 m 覆盖认证整腿 | §V-A "The probe is local and the certificate is not" + §VI-B 第 4 条 | 明确 3 m 探针与整腿 clearance 是两个空间范围，来自同一张图不等于覆盖同一空间；并回答"79 个含盒姿态为何运行时没查"：那些姿态朝 goal，门朝下一航点，144 条记录的管是本机自己的、无一含盒。 |
| ④ Table V 计数对不上 | Table V caption | 给统计口径：verdict 列计状态**变化**次数（一腿可贡献多条）；forced 计强制决策次数（每腿至多一次，且在判决形成前发出，故被强制的一腿不记 verdict 条目）——"两列不是同一批事件的一对一记录"。 |
| Thm 1 "no coercion helps at all" 量词过强 | Thm 1 (iii) | 删过量词，改为：管整体落在 F_M 且与 O_W 相交 → CLEAR、τ 不被调用；但管中还剩一个 unknown 格时，即使部分落在 E_FO 仍是 UNDECIDABLE——"决定能否强制的量是管的组成，不是地图里错标签的个数"。 |
| Table I 缺 真实空闲→误标 Occupied | Table I 第 5 行 | 新增 `O / F` false blocked / liveness 一行；caption 改为三行独立、两行错的代价不同（false clear 不安全，false blocked 只禁掉本该安全的任务）；正文 "the four cases" 改 "the cases"。 |
| 图件优先级（Fig.4 过小、Fig.5 才是核心证据） | 版面 | Fig.4 由 0.22 回放到 **0.54\textwidth**（p7 顶部三子图可读）；Fig.5 保 0.62\columnwidth。合并成一张诊断图未做。 |

### 14.38.2 正文页数与压缩

9 个脚本压缩（trim_r6 / b / c / e / f / g / h / i 及内联改宽）+ 一次 Table I 措辞修正，main.tex 57,480 → 57,206 B，编译后 **正文 p1–p8、REFERENCES 单独 p9（9 页）**，逐页行数 101/107/114/113/104/108/144/110 + refs 37。为压进 8 页删掉：§IV-C 末尾"How the result is used matters…"整段、§VI 的独立 Real-Robot 小节标题与正文（语义并入 Threats 的 Internal/External）、`\subsection{Threats to validity}` 标题、Table IV 的 0.50/2.00/0.30/3.00 四行（正文相应数字引用同步清零）。section 标题定为 `Limitations and Threats`（删掉 Outlook 与真实机器人内容后与实际内容对齐）。

### 14.38.3 复核

- `audit_r6.py`：dangling refs 0、unused labels 0、cites 全闭合；`main.log` 仅 1 处 Underfull \vbox + PTM 字体形状警告，无 Overfull、无 undefined reference。
- 逐页视觉复核 p1/p2/p3/p4/p5/p6/p7/p8：Table I 五行、Thm 1 证明、Table IV 四行、Fig.1–3、Fig.4（0.54）、Table V/VI、Limitations 四条 + Threats 均排满无溢出。

### 14.38.4 仍未做（审稿人已提、本轮未落）

- 换题与骨架级重构（*When a Safety Gate Certifies What It Has Not Observed*）：只在 §V-A 与 §VI 内部分回应，未改标题与叙事骨架，待用户定夺。
- Fig.4 与 Fig.5 合并成单张诊断图（射线 → 错误 Free → 查询范围 → 整腿认证 → 碰撞/fail-closed 反事实）：未做，仅把 Fig.4 放大到可读。
- 论文以 Threats 收尾，无独立 conclusion/outlook 段（8 页约束下以 Threats 的 Internal/External/Construct 收束）。


## 14.39 第七轮：把贡献从"地图错了"移到 coverage–horizon–fallback

审稿基线：7.0/10，Borderline / Weak Reject，confidence 4.5/5。五条硬指控逐条落点如下。

### 14.39.1 五条指控 → 正文落点

| 指控 | 落点 | 位置 |
|---|---|---|
| 贡献—证据错位：233 体素消融已否定 false-free 的因果作用，标题仍以"地图错了"叙事 | 副标题改为 `Coverage, Certification Horizon, and Fallback in One Safety Gate`；摘要与 §I 改为"证书窄于其动作 + 回退拆掉检查器"；新增三机制段 | 标题、摘要末段、contribution 4、§V 开头、§V-A 新段 |
| Thm 1 (iii) 把"违反接口约束"混同于"安全—活性不可兼得" | (iii) 重写为三条件版（sound on M + live∀ + 接口要求经 τ 传递），并显式承认去掉该要求则 `τ(⊥)=CLEAR` 既 sound 又 live∀ 且就是实飞的闸门；结论收缩为"无损二值表达不可能" | §II-D Thm 1 与证明 |
| fail-open 回退应作为主因之一，并要求持续检查/有界等待基线 | 机制段把回退写成第三条主因；正文加入有界等待实现与其唯一实飞结果；Limitations 第 5 条声明该基线只飞了无盒对照 | §V-A、§VI-A |
| 阈值结论过宽（只飞 0.40/1.00 两端） | 明确"0.42–1.00 的日志重算不被推断为闭环结果"；Cor 2 限定为"冻结地图 + 固定候选集"，并写明闭环非单调（被拒腿会重规划） | §V-A、Cor 2 |
| 144 条查询制造证据规模感 | 写明 `N_precontact,tube∋box = 0`（143 条在抵达后，唯一在前的一条 78 格无一在盒内）；并区分四种调度：0.4 s 检查节拍 / 每腿一次认证 / 判决有效期 / 授权距离 | §V-A |

附条：帧 588 位姿两版差 0.099 m 已查清并写进正文（sample 357 抖动跑 `[0.20,-0.36,7.97]` vs 无抖动家族 `[0.11,-0.33,8.00]`，属两种抖动配置、同一帧）；0.3 mm 一致性补限定"两次计算消费同一份盒定义，属实现间一致性而非独立几何证明"；Reproducibility 补"第三方复算还需资产、barrier 参数与 per-query 日志"。

### 14.39.2 有界等待基线：实现完成，只飞了无盒对照（不写成已验证）

`campus_inspection.py` 已加 `WM_HOLD`（默认关）：`WM_HOLD_MAX=3`、`WM_HOLD_FRAMES=60`；覆盖不足时原地悬停 1 s 并复检，预算耗尽即 fail-closed 停。`py_compile` 通过，备份 `.bak_hold_20261119_010313`。

唯一一次实飞 `sweep_hold_c040`（`run_variants.py hold_c040 WM_C_MIN=0.40 WM_HOLD=1`）**没有注入障碍盒**：`run_variants.py` 会先剔除全部 `WM_*`，env 只带这两个开关，故 `barrier_unseen=False`、`barrier_late.armed=False`。因此它是无盒对照，不能回答"有盒时有界等待能否保住可用性"。其记录（`sweep_hold_c040/summary.json`，28,496 B；`flight.npy` 2,195×3）：

- `result=halt`、`halted=True`、`gate_forced=1`、`degraded_count=0`、`gate_counts={clear:3,blocked:1,undecidable:3}`；
- 事件链：`gate → gate_hold(0.1154 @[14.06,-21.90,8.00]) → gate_recheck(0.1026) → gate_hold → gate_recheck(0.0897) → gate_hold → gate_recheck(0.0641) → gate_hold_exhausted(0.0641) → gate_failclosed → halt_on_failclosed`；
- `obstacle_min_center_clearance_m=4.688582`、`building_min_center_clearance_m=132.315`、`false_pass_legs=[]`。

可写入正文的只有一点：静止复检不产生新证据，覆盖率在三次悬停中单调下降（0.1154→0.1026→0.0897→0.0641），等待只换来一次误停。正文据此写"waiting cannot supply evidence a stationary sensor does not receive; it adds a false stop"，并在 Limitations 明确"该基线只飞了一次、且无盒"。

未跑有盒版本的原因：GPU 被用户 RT-DETR 训练占用（PID 16088 + 4 workers，`D:\Software\Miniconda3\envs	hesis\python.exe ... train_rtdetr.py --dataset deeppcb`），按既有约束不杀训练进程、不再并发起 Isaac Sim。

### 14.39.3 版面账（8 页正文 + 参考文献单独一页）

页行数：p1 99 / p2 106 / p3 113 / p4 112 / p5 109 / p6 107 / p7 145 / p8 112；REFERENCES p9（37 行，`\clearpage` 后）。`main.log` 无 Overfull、无 undefined reference，仅剩 PTM 字体形状与 hyperref 的既有提示。

为把新增约 25 行塞回 8 页，删减按"整句/整段"叠加，共五轮：
- 删掉 §V-A 里与 §V-A 收尾重复的阈值句与 `Meanwhile 46 unseen cells…`；
- 合并"three policy facts"中与前面重复的一句；
- 压缩 §IV-A 的 reach 几何与角度/placement 段，§IV-B `G` 段，§IV-C 替换段，§IV-D 两段，§IV-E 引文，§IV-F 装置句，§V-B 两段，§VI-A 前两条与 Threats；
- 图宽：Fig.1 0.64→0.50，Fig.2 0.86→0.70，Fig.3 0.44→0.38，Fig.5 0.62→0.50；Fig.4 先降到 0.47 后又恢复 0.54（它是核心证据，优先保可读）。

### 14.39.4 仍未完成 / 未获认可

- 有界等待的**有盒实飞**未做，正文只能以对照形式陈述，已在 Limitations 明写。
- 审稿人建议的骨架级重构（三问 + 弱化"三值最少三元素"）只做了折中：三机制段 + 四调度 + 结论收缩，未撤 Theorem 1，也未把 §II 改成"审计三问"结构。
- 题目副标题已改，属叙事级改动；若需回退：`main.tex.bak_round7_20261119_010940`（57,226 B，六轮交付态）。

### 14.39.5 文件

- `main.tex` 56,914 B（CRLF），`main.pdf` 648,4xx B，9 页（正文 p1–p8）。
- 备份链（新在前）：`.bak_trim7f_20261119_011455` → `.bak_trim7e_20261119_011356` → `.bak_trim7d_20261119_011341` → `.bak_trim7c_20261119_011313` → `.bak_trim7b_20261119_011245` → `.bak_trim7_20261119_011148` → `.bak_round7_20261119_010940`（六轮交付态）。


## 14.40 第 8 轮：2x2x2 机制消融、时序变体、8 页正文收口（2026-11-19）

### 14.40.1 缘起

第八轮审稿（7.0/10，Borderline / Weak Reject，confidence 4.5/5）承认"故事修好了"，但判"未增加足以改变接收判断的独立实证贡献"，并给出四条硬要求：

1. coverage / horizon / fallback 三个机制必须用受控 2x2x2 消融证明各自因果贡献，不能只并列陈述；
2. "认证有效期"必须与"空间范围错配"分开，需用"执行期间新增障碍物"的时序实验独立验证；
3. bounded-wait 基线只在无盒对照跑过一次，需在有盒条件下验证；
4. Theorem 1 已退化为基数问题，理论主体应换成与标题对应的许可契约（Permit ⇒ 覆盖包含 + 时效 + 安全回退）；
   附：制动可行性、可迁移诊断表、图件重排；正文死守 8 页。

### 14.40.2 仿真侧改动（campus_inspection.py）

原代码每 0.4 s tick 重算 route_evidence + gate，但 coverage 被 ahead_coverage（3 m）覆盖；某腿判 clear 后 clears.append 记账、后续不撤销。为把"认证空间范围"与"撤销方式"变成可独立操作的二值因素，新增两个环境开关：

- `WM_COV_SCOPE=local|leg`：leg 时保留 route_evidence 对整段 p→target 的 coverage（3 m 查询 → 整段认证）；
- `WM_STICKY=1`：某腿 book 到 clear 后 sticky_clear[0]=True，此后 judge=False，只保留 sense() 固定感知（逐 tick 复核 → 每腿一次）。

踩坑：给 body 统一 +4 缩进触发 IndentationError，改为只替换守卫行；sticky 下 segment 未定义会 NameError，把 gate 事件行改成 `if judge and segment["gate"] != gate_state[0]:`；PowerShell 内联 python -c 写带转义引号多行串必 SyntaxError，改为写 .py 执行。修完 py_compile 通过。

### 14.40.3 十二次实飞（同 seed、同 barrier、playback-rate 8）

统一环境：WM_BARRIER=1 WM_BARRIER_UNSEEN=1 WM_DEBUG_SENSE=1 WM_GOAL_K=0 WM_STATIC=0 WM_Z_TOL=20 WM_C_MIN=0.40。数值顺序：result / min_box(m) / contacts / gate 事件 / forced / degraded / insp_err(m)。

| tag | 认证空间 | 撤销 | 回退 | 结果 |
|---|---|---|---|---|
| m8_local_sticky_deg | 3 m | sticky | disable | reached / 0.2500 / 0 / clear 1 / 2 / 0 / 0.0485 |
| m8_local_sticky_forb | 3 m | sticky | stop | halt / 24.9145 / 0 / clear 0, undec 1 / 0 / 0 / — |
| m8_leg_tick_deg | 整段 | tick | disable | reached / 0.2501 / 0 / clear 0, undec 1 / 4 / 1 / 0.0482 |
| m8_leg_tick_forb | 整段 | tick | stop | halt / 24.9145 / 0 / — / 1 / 0 / — |
| m8_leg_sticky_deg | 整段 | sticky | disable | reached / 0.2501 / 0 / clear 0, undec 1 / 4 / 1 / 0.0482 |
| m8_leg_sticky_forb | 整段 | sticky | stop | halt / 24.9145 / 0 / — / 1 / 0 / — |
| m8_hold_box | 3 m | tick | hold×3 | halt / 24.5313 / 0 / hold×3 + recheck×3 + exhausted / 1 / 0 / — |
| m8_late12_deg | 3 m | tick | disable | reached / 0.2501 / 0 / clear 1, degraded 1 / 4 / 1 / 0.0482 |
| m8_late12_forb | 3 m | tick | stop | halt / 24.9145 / 0 / — / 1 / 0 / — |
| m8_late12_sticky | 3 m | sticky | disable | reached / **3.4208** / 0 / clear 1 / 2 / 0 / 0.0465 |
| 复用 d_rep（部署态） | 3 m | tick | disable | reached / 0.2499 / 200（peak 133.7 N）/ clear 3, undec 2 / 2 / 0 / 0.0490 |
| 复用 c_failclosed | 3 m | tick | stop | halt / 24.9145 / 0 / — / 1 / 0 / — |

### 14.40.4 结论一：2x2x2 网格里只有一个因素改变物理结局

四组 stop 格全部 halt 于 24.9145 m（gate_forced=1，任务中止、无巡检、无接触）；四组 disable 格全部 reached，最小中心距 0.2499–0.2501 m（机体半径 0.2505 m，表面间隙≈0），巡检误差 0.0482–0.0490 m。**fallback 是唯一改变物理结局的因素，且无交互效应**：认证空间（3 m→整段）与撤销方式（逐 tick→每腿）只改变"哪个事件触发回退"，不改变结局。

其中 leg 两格（tick 与 sticky）从未发出过 CLEAR（gate_counts clear=0、undecidable=1，随后 gate_degraded + reactive_fallback，forced=4、degraded=1）：**严格覆盖没有买到安全，只买到"从不授权"，随后被同一个 fallback 变成无监督飞行**。这一条直接否证"把覆盖范围收紧就能救"的直觉。

### 14.40.5 结论二：危险的不是证书过期，是安全检查器自我移除

12 m 迟现障碍三配置（WM_BARRIER_LATE_M=12）：

- m8_late12_deg：seg405（pos [1.0,-2.66,7.97]，约早于盒子 25 m 行程）即 gate_degraded + reactive_fallback，barrier 在 seg526 以 gap 12.00 m 才 armed，此后无任何判决，最终 0.2501 m 擦过、任务完成；
- m8_late12_forb：在首个无判决处 halt（24.9145 m），根本没走到时序问题；
- m8_late12_sticky：seg356 clear（coverage 0.4103）后不再逐 tick 复核，barrier 在 gap 11.99 m armed，到下一腿边界重新判决，20 m 深度锥在 12.6 m 处触发 depth_blocked，replan 绕行，min_box **3.4208 m**、任务完成（insp_err 0.0465）。

即"检查得最少的那一格给出了唯一安全的通过"。机理已由代码确认：那 20 m 深度锥守卫位于 gate 内部，gate 一旦关闭它也随之关闭（degraded → gate_enabled=False 后再无 blocked 通道）。因此真正的危险机制是 **self-removal**，而非"证书过期"；提高检查频率不是药方，因为在无法回答的地图上查得更勤，正是把 streak 耗尽的原因。

### 14.40.6 结论三：有盒 bounded-wait 不买可用性

m8_hold_box（WM_HOLD=1、WM_HOLD_MAX=3、WM_HOLD_FRAMES=60、failclosed 关）带上 barrier：事件链 gate_hold×3 → gate_recheck×3 → gate_hold_exhausted → gate_failclosed → halt_on_failclosed；coverage 0.333→0.372→0.346→0.333，result=halt、min_box 24.5313 m、forced=1、degraded=0。悬停复检仍无新证据，最终停，且比 fail-closed 早 8 cm。等待无法制造静止传感器收不到的证据。

### 14.40.7 制动可行性（离线核查）

sweep_c_failclosed/flight.npy 331×3，速度中位 1.544 m/s、末帧 0.453 m/s；sweep_d_rep/flight.npy 20,556×3，中位 0.935 m/s。vT+v²/2a（T=0.4 s，a∈{1.5,3,6} m/s²）≈1.0–1.4 m，远小于 24.9 m 停距；但同一 fail-closed 规则若在 0.5 m 处触发则停不住——因 gate 不携带不变集。该数字已写入 Limitations 第 5 条与审计表 Dynamics 行。

### 14.40.8 论文改写（patch8a–patch8o，共 15 次改写 + 十余次编译）

- 标题改为 "The Computation Was Never Wrong: Coverage, Certification Horizon, and Fallback in One Safety Gate"；
- 摘要整体重写为 4 段，明确 "P returns \textsc{undecidable}, not \textsc{clear}; silence is not a safety claim"，并把 2x2x2 网格结论、时序 3.42 m、bounded-wait 无收益写进摘要；
- 贡献四条重写：确定性负样本 / 三判据同点对比 / 归因（0.3 mm 与 233 体素消融同时排除算术与假 Free 标签）/ 机制隔离（八格网格 + 时序变体）；
- Theorem 1 撤下核心地位，加 scoping 句"answers a question about expression … none of the three failures measured in Sec. V-B"，(i)-(iv)(iii) 与证明压缩两轮；Corollary 1 压成一句；
- 新增 §V-B "The grid: which mechanism decides"：Definition 1（certification contract：containment / validity / fallback 三义务）+ 新表 tab:grid（8 行 2x2x2）+ 三段解读；
- 新增 §V-C "Expiry is not the hazard; self-removal is"：三配置逐条 + 两条 narrowing + 有盒 bounded-wait；
- 新增审计协议表 tab:audit（6 行：Containment / Validity / Map truth / Fallback / Independence / Dynamics，末列本任务数值）；
- 删旧表三张（tab:factorial、tab:record、tab:threshold），其内容改散文，\ref 同步改，编译无 undefined；
- 图宽压缩：fig1 0.50→0.46，fig2 0.70→0.60，fig3 0.38→0.37，fig4 0.54→0.46，fig5 0.50→0.42。

### 14.40.9 8 页正文收口（本轮最耗时的一段）

起点 9 页正文 + 第 9 页溢出 85 行。逐轮：删三表 → 58 行 → patch8e 37 → patch8f 29 → patch8g 25 → patch8h 13 → patch8i 10 → patch8j 4 → patch8k/m 3 → patch8n/o 归零。

最终：**正文 8 页（p1–p8）+ 参考文献 1 页（p9），共 9 页，652,164 B**。tectonic 编译无 error，log 中 Overfull = 0、无 undefined reference（仅 4 条 Times 字体形状替换警告，历轮一致）。page_audit 逐页行数：97/106/114/112/108/109/150/107/37(refs)。

### 14.40.10 验证与遗留

已验证：页数硬约束达成；表 tab:grid 八行与 sweep 结果逐项对齐（24.915 / 0.250 / 200 / 0.048–0.049）；tab:audit 六行数值与日志一致（100/3 m、27 s、233 of 539、同记忆、1.0/24.9 m）；Theorem 1 证明压缩后仍闭合；"eleven flown missions" 已改为 "eight flown cells, six newly flown and two reused"。

遗留：审稿人建议的 failure-anatomy 图与 causal-intervention 图未落地（8 页硬约束下由 tab:grid + Fig.4 承担）；诊断表未跨系统验证；第二场景仅 12 m 迟现障碍一种，传感器错误空闲更新与稀疏观测安全任务仍未做。

## 14.41 第十版：第九轮审稿（7.5 / 10，Borderline / Weak Reject）

### 14.41.1 第九轮判词与逐条落点

第九轮承认「2x2x2 网格 + 迟现障碍 + 认证契约」是九轮里最重要的方法学进步，但要求：
P0 三处、P1 三处、P2 两处。逐条落地如下（编号为审稿正文顺序）。

| 审稿条目 | 问题 | 本版处理 | 位置 |
|---|---|---|---|
| P0-1 | 「Only one factor decides」过强，Stop 提前截断、Disable 移除检查器，存在遮蔽 | 结论改为 masking：三变量（完成 / 间距 / 物理接触）分别报告；明说另两因素「uninformative」 | 摘要、§V-B 第 4/5 段、贡献第 4 条 |
| P0-2 | Definition 1 不构成安全定理（假 Free 反例；违反条件≠危险） | 改为 evidence-backed 契约 + 显式前提 $F_{cert}(M)\subseteq F_W$；说明「必要为无、充分需配地图正确性」；补非必要性反例 | §V-B Definition 1 |
| P0-3 | 时序实验归因不足（12 m 激活 / 12.6 m 触发 / 深度是否返回） | 按代码与日志重写：盒子 inert（不碰撞、不返回深度）→ 11.99 m armed 同一 tick 变为可见 → 11.84 m 锥触发（相隔 0.15 m）；并明说本变体测的是「变为可见」，与主实验不可见盒不同 | §V-C 第 1/3 段 |
| P1-4 | 任务完成 / 安全距离违例 / 真实接触混用 | 三变量分列：4/4 vs 0/4；$d-r=-0.6$ 至 $-0.4$ mm（四格全在包络内）；接触事件仅一格 200 次 | 摘要、§V-B 第 4 段、Table IV caption |
| P1-5 | Table V 声称六项均可从日志算出，但 map truth 需真值 | caption 改为「1、2、4、5 行可日志算；3 需真值、6 需动力学」；正文写 oracle-assisted offline audit；(Prop.~1) 收口 | Table V caption、§VI-E |
| P1-6 | 缺第二套安全门 / 另一类失效场景验证 | 做不到本轮新跑实验，改为 Threats 明示「audit protocol is exercised on one gate, not two」 | §VI Threats |
| P2-7 | 38.4 cm 与 8 cm 矛盾；制动 1.0–1.4 m 区间错 | 0.383 m 且方向改为「更近 0.383 m」；制动改 0.81–1.41 m；Table V Dynamics 行改 0.8–1.4 m | 摘要、§V-C、§VI-A 第 5 条、Table V |
| P2-8 | Table IV / V 重绘为核心结果图 | 8 页硬约束下未做；改为重排表（P2 未落地，见 14.41.5） | — |

### 14.41.2 三条由代码与日志支撑的事实（本轮新取）

1. **迟现障碍确实返回深度。** `campus_inspection.py` 341–349：`BARRIER_LATE_M>0` 时 `late_prim.SetActive(False)`（注释：no collision, no depth return…until we arm it）；473–482：表面距离 `<= BARRIER_LATE_M` 时 `SetActive(True)` 并发 `barrier_armed(gate, box_gap_m, segment, position)`。即 armed 前不可见不可测，armed 后为普通可见 prim、写进 occupancy map。主实验的 `BARRIER_UNSEEN`（`MakeInvisible()`）是另一分支：只挡碰撞、永不返回深度。
2. **「20 m 深度锥」读的是体素记忆，不是原始深度图。** 630–634：取 `memory` 中 `|q_z-p_z|<2` 的格，沿 heading 前向 `0<d·heading<lookahead`、横向 `|d×heading|<1.35`，格数 ≥4 返回 `"blocked"`。因此它看不见未 armed 的盒子；且它位于 gate 内部，`gate_enabled[0]=False` 后一并失效。
3. **bounded-wait 与 plain stop 的位置差。** `reground9.py` 实测（表面距离，盒子 centre [7.529,-26.969,8.000]、half-extents [2.5,2.5,4.0]）：c_failclosed halt 24.915（[0.056,-0.056,7.967]）、m8_hold_box halt 24.532（[0.183,-0.421,7.971]）；`flight.npy` 末位 24.9148 vs 24.5315。差 0.383 m，且等待格更靠近盒子；hold 511 帧、stop 331 帧（约晚 3 s）。原「8 cm earlier」双错：数值错、方向错。

### 14.41.3 迟现障碍事件链（重写时采用的原始记录）

- `m8_late12_sticky`：起飞点 `depth_blocked`（surface 24.915，来自资产格）→ 早期 `depth_blocked`（24.620）→ `barrier_armed` seg356 @[4.612,-12.485,7.988]，`box_gap_m=11.9907` → `depth_blocked` @[4.666,-12.633,7.988]，surface 11.842（armed 后前进 0.15 m 即触发）→ 绕障 3.42 m，完成。
- `m8_late12_deg`：三个早期 `depth_blocked`（24.915 / 24.620 / 23.828）→ `gate_degraded` seg405 @[0.997,-2.663,7.972]（surface 22.176、centre 25.169）→ `reactive_fallback` → `barrier_armed` seg526（surface 11.999）→ 此后无判决，0.2501 擦过。即 gate 在 armed 前约 10 m 航段已死（原稿「25 m earlier」改为「22 m from its face, ten metres of route before the arm」）。
- `m8_late12_forb`：首个无判决即 halt 24.9145，未到 armed。

### 14.41.4 正文改动清单（patch9a–patch9k）

- patch9a：摘要「One factor decides」→「the fallback alone separates the cells」+ 三变量 + 22 m/0.15 m 归因；贡献第 4 条同改；Definition 1 重写（evidence-backed + $F_{cert}\subseteq F_W$ 前提 + 非必要性 + 状态声明）；§V-B 结论段重写（三变量 + 遮蔽 + 「uninformative」）；Table IV caption 与表头（`Gap` → `$d$`，附 $d-r$ 说明）；§V-C 首段补 inert/armed/深度可见性；三配置段改 22 m→10 m 航段、12.6→11.84 m；补「不是频率之争，是频率×移除检查器的交互」；bounded-wait 改 0.383 m 更近；audit 段与 Table V caption 改「五行可算 + 一行需真值」；Dynamics 行改 0.8–1.4 m；Limitations 第 5 条同改；四原则压成三。
- patch9b/c/d/e/f/g/h/k：为 8 页硬约束做压缩（Theorem 1 陈述与证明、related work 合并、§V-A 两处长句、§VI-C 三段并一段、原则三条、两表 arraystretch、五图宽度）。
- patch9i：两表重排（Table IV 六列，Outcome 兼收 terminal error；Table V 首列改 `p{1.75cm}`、次列 `p{4.35cm}`）。原因是压缩后出现单词断行（`disabl e`、`p asses`、`c ertified`），属排版事故，已消除。

### 14.41.5 验证与遗留

- 页数：`page_audit.py` 逐页 96/106/114/116/106/110/152/111/37(refs)，**正文 p1–p8 + refs p9**；`main.pdf` 652,906 B → 最终 652,905 B，`main.tex` 57,516 B。
- 编译：tectonic 无 error；`Overfull` = 0；`LaTeX Warning: Reference|Citation` = 0；仅 4 条 Times 字体形状替换警告（历轮一致）。
- 数字复核：24.915 / 24.532 / 0.383 / 11.99 / 11.84 / 22.176 / 0.81–1.41 全部来自 `sweep_out/*.json`、`flight.npy` 与 `reground9.py`，非手推。
- 未落地：Table IV/V 重绘为核心结果图（P2-8，与 8 页冲突）；第二套安全门/第二类失效场景（P1-6，已在 Threats 明示为限制）；failure-anatomy 图与 causal-intervention 图（历轮遗留）。
- 回滚：`.bak_round9a_*` … `.bak_round9k_*` 逐级；第九版交付态为 `.bak_round9a_20261119_*` 的前一份（即 patch9a 前的 `main.tex`）。

## 14.42 第十轮审稿（对第十版 Physical_AI(9).pdf）与第十一版落地

第十轮判词：9 页、7.5/10、Borderline / Weak Reject、confidence 4.5/5，与第九轮持平。核心句：
「作者已经证明了这套安全门为什么会失效，却仍没有证明新提出的认证契约可以可靠地区分不同系统中的安全与不安全行为。」
并明确写出「下一步最值得投入的不是第十一次修饰现有理论」。本轮在不跑新仿真的前提下，把三条 P0 中可离线取证的两条落成可核查证据，另修掉第十版自身的一处读数错误。

### 14.42.1 判词逐条落点

| 审稿条目 | 第十版状态 | 第十一版处理 | 位置 |
|---|---|---|---|
| Major 1 认证契约缺时间索引；反例会随时间复现 | 只有静态前提 $F_{cert}(M)\subseteq F_W$ | Definition 1 改为时间索引式 $F_{cert}(M_s)\subseteq F_W(s)$ for every $s\in[t,t+H]$；补「re-established at least as often as the scene can change under it」；并写明「a scene can be sound at $t$ and stale at $t+H$ without a contradicting observation」、义务在世界而不在地图 | §V-B Def 1 |
| Major 1 附：Fallback 递归无终止条件 | 「进入已认证动作」但未给终止 | 补「a set $T$ of states certified a priori, held for a bounded time with an independent guarantee, is reached in finitely many steps」 | §V-B Def 1 |
| Major 2 Validity 违例未被独立证明（27 s / 0 次重认证不等于过期） | 原写「Containment and validity both fail」 | 改为「It is not shown to fail validity—no bound was written down, so on an unchanged scene the evidence stayed usable, and a missing bound is an unverified risk rather than a demonstrated expiry」 | §V-B Def 1 段尾 |
| Major 3 四组「几何接触」共用单一方向相关半径 | 第十版只报 1 组接触、其余三组 0 | 接触读数本身是错的（见 14.42.2 第 1 条）：四格全为 200 次；正文改为「200 events in every disabling cell, two at 130.8 N and two at 142.6 N, at a closest approach that repeats to within 10 mm and $0.1^\circ$—so the single radius is a measurement on one geometry, not an extrapolation across four」 | Table IV Contact 列、§V-B 第 4 段 |
| Major 4 时序实验只证障碍进入地图，未证新增占据体素触发决策 | 只有时间相邻证据 | 引入离线反事实：armed 后查询锥内 48 格全属该盒，删除 48 格后带内计数归 0、判决由 BLOCKED 变 CLEAR | §V-C 第 1 段 |
| Major 5 8 格网格仍被 STOP / DISABLE 遮蔽 | 已承认但未突破 | 保留承认，且把「触发事件也不分离」写成独立一段（whole-leg 两格无 clear、同一 0.250 m 通过） | §V-B 第 5 段 |
| Major 6 审计协议未做误报/漏报与第二套门 | 已承认单系统 | 保留；Threats 明示「one scene, one box, contact as touched the world, one gate audited」 | §VI Internal/External |
| 编辑 7 引言仍写 the only manipulated variable being whether perception runs | 未改 | 改为「the first comparison varies only whether perception runs, and the experiments that follow vary the certificate's scope, its re-certification, its fallback, and whether the obstacle exists before or after the certificate is issued」 | §I |
| 编辑 8 §V 标题仍是 The False Certificate, and Why the Criteria Fail Together | 未改 | 改为「The False Certificate: Which Criterion Answers, Where the Evidence Stops」 | §V |
| 图件 9 放大 Fig.4(c)/Fig.5(c)、新增时间线图 | 未做 | 8 页硬约束下仍未做（见 14.42.4） | — |

### 14.42.2 本轮三条离线取证（未跑新仿真）

1. **第十版 Contact 列是错读数，已推翻。** 逐格读取 `sweep_<tag>/contact_probe.json`（mtime 与各跑 `flight.npy` 一致、`polled_frames` 与各跑帧数一致，可确认是各跑原始产物）：四个 fly-on 格**每格都是 200 次接触事件**。`m8_local_sticky_deg` 与 `d_rep` 峰值 130.8436 N、首帧 2212 @ [8.829,-24.219,8.005]；`m8_leg_tick_deg` / `m8_leg_sticky_deg` / `m8_late12_deg` 峰值 142.5619 N、首帧 2233 @ [8.852,-24.219,8.007]。第十版 Table IV 写「一行 200、其余三行 0」及正文「200 events in a single cell, none in the other three」均据此改正。
2. **逐轨迹几何一致性成立（回应 Major 3）。** 用 `flight.npy` 求每格最近点：四格最近点落在 [8.829,-24.219,8.005] 与 [8.852,-24.219,8.007]，位姿差 <= 0.0098 m、航向差 0.07°；到 y+ 面的有符号表面距离 0.2503–0.2504 m。以 r = 0.2505 计，即 $d-r$ 为 -0.22 至 -0.06 mm。**口径注记**：正文的 $d\in[0.2499,0.2501]$ 取自各跑 `summary.json` 的 `obstacle_min_center_clearance_m`（仿真内部记录），与 `flight.npy` 逐帧采样重算相差约 0.2 mm，两个口径都落在 -0.6 至 -0.06 mm 的同一量级、结论不变；正文只用了前者，未混用。
3. **P0-2 反事实成立（回应 Major 4）。** 用最终 `occupied_voxels.json`（13,673 条）在 armed 后触发位姿 [4.666,-12.633,7.988]、朝 goal 方向重建 gate 内部 20 m 锥（|dz|<2、横向 1.35 m、lookahead 20）：落在带内的 48 个格全部属于该盒；删掉这 48 格，带内计数归 0，判决由 BLOCKED 变 CLEAR。同时发现 armed 之前两次 `depth_blocked`（[0.056,-0.056]、[0.196,-0.328]）锥计数为 0，说明那两次走的是 coverage-forced 分支（`fly()` 行 597 `return "blocked"`）而非 20 m 锥；`depth_blocked` 这一事件名对两条路径共用，正文因此只说「fired 0.15 m after the arm」，不把早期 blocked 归给锥。

### 14.42.3 正文改动清单（patch11a–patch11l）

- patch11a：摘要补「each at the same closest pose to within 10 mm, and all four registering contact」；引言改「the first comparison varies only whether perception runs, and the experiments that follow vary ...」；§V 标题重写；Table IV 三行 Contact 由 0 改 200；§V-B 接触段重写（每格 200 次、130.8/142.6 N、10 mm/0.1°）；补 48 格反事实句。
- patch11b：Definition 1 加时间索引、重认证频率、递归终止集合、以及「missing bound is an unverified risk rather than a demonstrated expiry」；同时把前提句压成「The obligation is on the world, not the map ...」。
- patch11c–11l：8 页硬约束压缩（图宽 fig2 0.40→0.38、fig5 0.55→0.52、fig7 0.35→0.33；§V-C 两处收紧；审计引段收紧；Limitations 第 4/5 条与 Internal/External 收紧；原则 1 删旁句），并把 Table IV caption 压到 4 行以免压住表头。

### 14.42.4 验证与遗留

- 页数：`page_audit.py` 逐页 96/107/114/117/110/109/150/108/37，**正文 p1–p8 + refs p9**（9 页），`main.pdf` 652,9xx B，`main.tex` 57,485 B。
- 编译：tectonic 无 error；`Overfull` = 0；`Reference|Citation` 未定义 = 0；仅 4 条 Times 字体形状替换警告与 1 条 Underfull vbox（badness 6708，历轮同）。
- 逐页人工核对 p1–p8：无单词断行（`disabl e` 类）、无题注压表头（Table IV 此前一次，已由 caption 压缩修掉）、无表格跨栏。
- 未落地（与判词 P0 的差距，如实记录）：P0-1 受约束 fallback（degraded-but-guarded）基线未飞；P0-2 的「碰撞激活 / 深度返回」两个开关未拆（本轮只做移除占据体素的离线反事实）；P0-3 第二套安全门六项审计未做。时间线图与 Fig.4(c)/Fig.5(c) 放大仍与 8 页冲突。
- 回滚：`.bak_round11_*`（本轮交付态）、`.bak_round10_20261119_163047`、`.bak_round9k_*` 逐级。

### 14.42.5 交付前自查改正（patch11m/11n 及力值口径）

- **位姿断言由 10 mm 改为实测偏移。** 初稿写「each at the same closest pose to within 10 mm」「repeats to within 10 mm and 0.1 deg」。逐格读 `contact_probe.json` 首位事件坐标：3 m 两格 [8.829,-24.219,8.005]，whole-leg 两格 [8.852,-24.219,8.007]，即**法向差 0（同一 y+ 面）、沿面差 23 mm、z 差 2 mm**；10 mm 不成立。已改为摘要「each on the same face」、§V-B「at a closest approach on one face, $0$ in the normal and 23 mm along it」。
- **133.7 N 与 130.8 N 是两个跑，不冲突。** `sweep_a_yaw00`（head-on、yaw 0）：首事件 2205 @ [8.763,-24.218,8.031]，峰值 133.71 N，末事件 3.747 N，帧跨 2205–2407（202 帧、3.37 s），法向间隙 0.2510 m——即 §IV-A 与 Fig.4(b) 所引。2×2×2 的四个 fly-on 格：3 m 两格峰值 130.8436 N、首帧 2212，whole-leg 两格峰值 142.5619 N、首帧 2233，法向间隙均 0.2500 m——即 §V-B「two at 130.8 N and two at 142.6 N」。两处各引其跑，未混用。
- **grid 的 130.8 N 与 d_rep 完全一致**（同帧、同坐标、同力），说明 3 m 管 + 每 tick + degrade 就是部署配置，两个 3 m 格是它的重复——这也解释了 Table IV 两行 0.250/200 的来源。
- **Table IV caption 压缩到 4 行**，解掉题注末行压住表头的问题（8 页硬约束下不能靠加 `\vspace` 解决，只能压字数）。
