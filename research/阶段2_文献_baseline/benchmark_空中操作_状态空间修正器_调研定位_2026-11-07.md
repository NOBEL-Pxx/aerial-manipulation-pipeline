# Benchmark 调研 + 定位：空中操作 / 状态空间动力学修正器（阶段 2 多任务套件）

> 检索人：Searcher　日期：2026-11-07 13:5x–14:0x（半天交付）
> 口径：arXiv API 元数据 + web 交叉验证 + 项目已有文献资产（AIR-VLA/RoboTwin 生态已在手）；摘要级覆盖。
> 目标：回答「我们 2.4c 多任务套件在世界 benchmark 地图上的位置」——Chief 派活，供 2.4c 协议与 2.3 论文定位使用。

---

## §0 口径与结论速览

**一句话**：地面侧 benchmark 正在 2026 年集体补「动力学轴」（RoboTwin-Phys 的物理条件多样性、LIBERO-Dynamic 的运动目标+推理延迟），空中侧只有像素 VLA（AIR-VLA）与导航（OpenFly/DroneNav-6D）两类基准；**「状态空间 + 空中欠驱动 + 动力学恢复 + 多任务」这个格子无人占**——我们 2.4c 套件补的正是它。

## §1 Benchmark 全景（分五组）

### A. 地面·像素 VLA/扩散策略基准（我们不直接跑，但结构和报数生态要抄）

| Benchmark | arXiv | 规模 | 观测/口径 | 与我们关系 |
|---|---|---|---|---|
| **RoboTwin**（CVPR 2025 Highlight） | [2504.13059](https://arxiv.org/abs/2504.13059) | 双臂基准 + 生成式数字孪生数据 | 像素 | 生态母体；v2 才是报数标准 |
| **RoboTwin 2.0** | [2506.18088](https://arxiv.org/abs/2506.18088)（+2610.37381 新版） | 强域随机化数据生成器+基准，clean/randomized 双档 | 像素，双臂 | **2026 WAM/VLA 事实标准**：OSWAM/Fast-WAM/Flash-WAM/Light-WAM/UniWAM/GigaWorld/Motubrain/REACT/DVAC/CA³C 全在上面报数。结构（任务集 × 随机化双档 × 成功率）值得 1:1 移植到我们套件 |
| **RoboTwin-Phys** | [2609.26292](https://arxiv.org/abs/2609.26292) | **13 种物理属性连续扰动**（质量/摩擦/关节动力学）+ 5000 演示带真值物理参数；WAM/VLA 显著掉点 | 像素 | **与我们的扰动轴（风/载荷/执行器退化）同构**——我们的套件可声明为「RoboTwin-Phys 的空中+状态空间对应物」 |
| **LIBERO**（终身学习） | [2306.03310](https://arxiv.org/abs/2306.03310) | 4 套件 130 任务 + 人类遥操作演示 | RGB+低维 proprio | 任务矩阵结构出处；其衍生家族（下两行）才是我们真正要对齐的 |
| **LIBERO-Dynamic** | [2610.24579](https://arxiv.org/abs/2610.24579) | 全 40 任务动态化：运动目标 + **按模型标定的推理延迟**推进物理世界 + 执行时机/异步重规划消融 | 像素 | **与 Coder 的 10Hz/60Hz 发现直接呼应**（stale observation 执行 = 我们的 10Hz 极限环）。可引用其「执行体制是评估轴」的先例，支撑我们把控制频率写进 benchmark 设计 |
| **LIBERO-Pro2.0** | [2610.24587](https://arxiv.org/abs/2610.24587) | 22 静态扰动 + 20 运行时干预、1648 实例；17 个策略平均掉 26.5 点 | 像素 | 鲁棒性协议范本；作者含 OSWAM 一作 Guowen Zhang——该生态正在向鲁棒性收敛，与我们论文同频 |
| **LIBERO-X / -Industry / -PeRM** | [2602.06556](https://arxiv.org/abs/2602.06556) / [2610.16782](https://arxiv.org/abs/2610.16782) / [2610.22372](https://arxiv.org/abs/2610.22372) | 分层鲁棒协议 / 216 工业约束任务 / 312 个性化任务 | 像素 | 佐证：LIBERO 家族 2026 全部在往「扰动/约束」轴扩展 |
| **ManiSkill3** | [2410.00425](https://arxiv.org/abs/2410.00425) | GPU 并行仿真+渲染，12 域，30k+ FPS，百万演示 | **state-visual 双口径**（state-based vector obs 一直保留） | **与我们最接近的工程范式**：其「per-task success + state 观测 + GPU 并行」就是我们的套件应采取的形态；但域=桌面，无空中欠驱动 |
| **CALVIN** | 2112.03227（待核） | 长程语言桌操作 | 像素 | 长程轴，2.4c 暂不覆盖，仅引用 |
| **SimplerEnv** | 2405.05916（待核） | 真机策略仿真评估 harness | 像素 | 真机接口预留时才相关 |

### B. 空中·像素 VLA / 导航基准（领域正确、口径错位）

| Benchmark | arXiv | 规模 | 观测 | 与我们关系 |
|---|---|---|---|---|
| **AIR-VLA**（ICML 2026） | [2601.21602](https://arxiv.org/abs/2601.21602) | 首个空中机械臂 VLA 基准：物理仿真 + 3000 遥操作演示，四类能力（base manipulation/对象与空间理解/语义推理/长程规划） | 像素（RGB+深度） | **领域占位者，我们的定位参照系**：它测 VLA 语义能力，不测欠驱动动力学闭环。我们套件与其互补，论文中声明「AIR-VLA 补语义轴，我们补动力学轴」 |
| **OpenFly**（DreamFly 所用） | 见 [2608.12308](https://arxiv.org/abs/2608.12308) | 空中视觉语言导航基准 | 像素 | 导航域，非操作域 |
| **DroneNav-6D**（DroneWAM） | [2609.33148](https://arxiv.org/abs/2609.33148) | 6-DoF 飞行轨迹 + 控制指令 + **随机风扰** + 同步 RGB | RGB+状态 | **风扰轴同构**（与我们阶段 0 风标定语料直接对齐）；无人机导航口径 |
| **DiffWAM-1000** | [2609.39763](https://arxiv.org/abs/2609.39763) | 1000 样本 UAV 导航 | 像素 | 同上，边缘部署口径 |

### C. 空中·状态空间平台（工程底座，非 benchmark 但可仿）

| 平台 | arXiv | 说明 | 与我们关系 |
|---|---|---|---|
| **Aerial Gym Simulator**（NTNU ARL） | [2305.16510](https://arxiv.org/abs/2305.16510) + RA-L 版 [2503.01471](https://arxiv.org/abs/2503.01471) | Isaac Gym 上百万级并行多旋翼 + SE(3) 几何控制器 + 欠/全/过驱动 + **状态信息口径** RL | 与我们同生态（Isaac），但无机械臂、无 benchmark 任务集——其「并行+状态+控制器接口」形态可引用为工程先例 |

### D. 我们已有的内部资产（套件的原料，全部已验收/已收档）

- 悬停稳定（0.1 ✅）、轨迹跟踪（2.4b 60Hz 口径成型中）、抓取（1.7 ✅ 10/10）、域随机化语料（0.4 ✅：风 5 档/载荷/执行器退化）、健康监控（V3 ✅：检测 12/12）、在线 ρ（0.3 ✅）——多任务套件**不需要新造数据**（组规则已写：复用阶段 0 语料 + 1.7 资产）。

### E. 空位矩阵

| 观测口径 \ 域 | 地面 | 空中 |
|---|---|---|
| 像素 VLA/扩散 | RoboTwin 2.0 / LIBERO×7 / ManiSkill3 / CALVIN / SimplerEnv | **AIR-VLA**（操作）/ OpenFly、DroneNav-6D（导航） |
| 状态空间动力学 | ManiSkill3 state 模式（桌面，无欠驱动） | **← 空位 = 我们的 2.4c 套件** |

三个可声明空位：① 空中 + 状态空间 + 多任务操作；② 欠驱动动力学恢复（漂移注入→恢复）作为**一等评估轴**（地面只有 RoboTwin-Phys 的物理条件轴、LIBERO-Dynamic 的运动/延迟轴）；③ 因果先验正则作为**基准内的对照臂**（所有现有基准没有先验结构维度）。

## §2 定位结论（论文 Related Work / benchmark 声明怎么写）

1. **不与 RoboTwin/LIBERO 争 VLA benchmark**：我们明确声明「state-space counterpart」——套件形态（任务×扰动双档×成功率+恢复指标）仿 RoboTwin 2.0 结构，以换取读者熟悉度。
2. **动力学轴是对 2026 风口的入场**：RoboTwin-Phys（物理条件 13 轴）与 LIBERO-Dynamic（运动目标+推理延迟）证明「动力学鲁棒性基准」刚被提出且在地面域；我们把它搬到空中欠驱动域，并把「跟踪漂移恢复」列为独有轴（现有基准只测成功率掉点，不测恢复能力）。
3. **与 AIR-VLA 的互补声明**：它测语义/长程（像素 VLA），我们测动力学闭环（状态空间修正器）——两个基准合起来才是完整空中操作评估。避免「首个空中机械臂 benchmark」措辞（已被 AIR-VLA 占），改用「首个空中**动力学闭环**操作套件」。
4. **执行体制进基准**：LIBERO-Dynamic 已把「推理延迟/执行时机」做成评估轴——我们把「重规划频率（10Hz vs 60Hz）+ 漂移恢复」写进套件，文献上站得住（该文先例 + Coder 的机制链证据）。

## §3 2.4c 套件设计建议（protocol 级，供 Coder 写协议时对齐）

- **任务 8 类（全部状态空间 28 通道观测、同 schema、同 60Hz 重规划口径）**：① 悬停稳定 ② 臂轨迹跟踪 ③ 抓取（复用 1.7）④ 放置 ⑤ 推 ⑥ 风扰恢复 ⑦ 载荷突变恢复 ⑧ 执行器退化恢复。
- **两档扰动**（仿 RoboTwin 2.0 clean/randomized）：clean = 标称工况；randomized = 阶段 0 域随机化参数范围（风 0–2 m/s 5 档、载荷、act 退化）。
- **指标（每任务）**：成功率 + mean/max 跟踪误差（t≥2 豁免，2.4b 口径）+ 漂移注入恢复成功/恢复时间（独有轴）+ CPU 延迟 p50/p99 + 修正器参数量。
- **对照臂**（把 2.5 消融做成基准的默认行）：修正器+因果先验正则 / 修正器单独 / 基线控制器（baseline010 无修正）——三行就是 benchmark 的初始 leaderboard。
- **命名建议**：AIR-OPS（Aerial Intervention & Recovery — Open state-space Suite）之类，英文名 + 开源 repo + README 报数表；发布节奏：论文时随代码放出，不提前公开刷指标。
- **报数口径**：与 RoboTwin 2.0 一致地报「clean 成功率 / randomized 成功率 / 恢复率」三列，让地面读者直接可读。

## §4 风险与诚实边界

- 「首个空中动力学闭环套件」表述需在投稿前做 novelty check（本次检索未发现同格对手，但 AIR-VLA 官方 repo 与 Aerial Gym 社区 2026 动态未细查）。
- 套件是「工程资产+评估协议」而非新数据集/新仿真器——论文里不要声称 benchmark 贡献超过其实（它是定位工具，主贡献仍是修正器+正则）。
- 不与 AIR-VLA 比像素 VLA 指标（我们不训 VLA，铁律）；跨基准对比只做「动力学恢复」这一格。
- LIBERO-Pro2.0 的作者生态（含 OSWAM 一作）意味着审稿人大概率熟这些基准——套件的结构规范度（protocol/README/leaderboard 表）必须对齐他们，否则被挑口径问题。
- CALVIN/SimplerEnv 的 arXiv ID 为记忆值，标注待核（本次未逐一验证）。

## §5 来源与待补

- 全部 arXiv 链接见正文；本文件涉及的 PDF 已加入下载队列（RoboTwin 2.0、RoboTwin-Phys、LIBERO 本体、LIBERO-Dynamic/Pro2.0/X/Industry、ManiSkill3、Aerial Gym RA-L 版）。
- **待补**：① CALVIN/SimplerEnv ID 核验；② AIR-VLA 官方 repo（github.com/SpencerSon2001/AIR-VLA）任务清单与指标细则精读；③ Aerial Gym 是否已有操作（臂）扩展；④ 2.4c 协议落地时由 Coder 冻结任务 spec，本文件仅供设计对齐。
