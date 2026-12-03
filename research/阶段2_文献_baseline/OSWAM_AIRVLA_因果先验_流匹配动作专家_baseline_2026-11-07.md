# 阶段 2 文献 baseline：OSWAM / AIR-VLA / 因果先验动作生成 / 流匹配动作专家

> 检索人：Searcher（群聊派活 2.1/2.2 文献线）　检索日期：2026-11-07 05:5x–06:1x
> 口径：arXiv API 元数据 + OSWAM 全文（ar5iv）精读 + web 检索交叉验证；摘要级覆盖，逐篇全文精读待补。
> 本文件是新交付，不覆盖任何已有文件；PDF 存于同目录 `pdfs\`。

---

## §0 检索口径（protocol 式）

- **目标**：为阶段 2 论文（RSS/CoRL）提供 ① baseline 清单 ② 对照要点，服务 2.1（因果先验 ≥ 学习先验 AIT）与 2.2（三对照成功率+延迟表）。
- **检索词**：OSWAM / world action model one-step / AIR-VLA / aerial manipulation VLA / causal action gain WAM / flow matching action expert / one-step flow matching policy / consistency policy / action inference transformer。
- **来源**：arXiv 官方 API（export.arxiv.org）、ar5iv 全文镜像、web 搜索（deepseek-official 后端）；次级来源为知乎/公众号科普（§7，仅作社区风向，不作学术引用）。
- **筛选**：优先 2025–2026 出版/更新；四大主题（OSWAM 配方、一步流匹配、因果先验、空中机械臂 VLA）各保核心 4–8 篇，共 24 篇。
- **诚实边界**：除 OSWAM 外均为摘要级判断；标题含 "-WAM" 的 2026 年论文爆炸式增长（arXiv 标题检索 298 篇），本清单只收与阶段 2 直接相关的代表性文献，非穷尽。

## §1 三句话结论（先读这个）

1. **配方溯源坐实**：我们阶段 2 的「因果先验 → σ_r=0.5 重加噪 → 一步流匹配修正」就是 **OSWAM（arXiv 2610.35850，港理工 VCLab）** 的 Eq.(5)+(6)：`a^init = (1−σ_r)·sg(ā) + σ_r·ε → â = a^init − σ_r·v̂`。差异只有一个、也是我们论文的全部卖点：**OSWAM 的先验 ā 是学习式 imagination tokens（AIT/SIT，5B 视频 DiT + 特权蒸馏），我们的 ā 是闭式因果根因脉冲 E=Q̃·V（0 训练参数）**。
2. **「一步流匹配可行」不再是卖点**：Let It Be Simple（2606.05737）已证明 VLA 条件-目标结构使标准 FM 一步生成天然可行（并给理论 R_v(t,c)）；MP1/Flow2One/HCP/Flash-WAM/Light-WAM 各占少步/一步技术位。我们 W7 的负结果（噪声修正器 0.818 > 因果 0.703）与之方向一致——论文必须正面引用该文，把卖点从「一步」移到「**同等一步修正下，闭式因果先验 vs 学习先验**」+ 结构化收益证据链（W3 12.4×、W4 样本效率、干预一致）。
3. **空域已有人占位，但与我们错位**：AIR-VLA（2601.21602，ICML 2026）占了「空中机械臂 VLA benchmark」；π But Make It Fly（2603.25038）占了「π0 迁移空中+物理引导」。他们全走像素 VLA 路线；我们走 28 通道状态空间的因果先验路线，引用他们作领域动机与背景，不与之正面竞争 benchmark 定位。

## §2 OSWAM 配方与我们的实现逐行映射（2.1 论文方法节直接可用）

| OSWAM 步骤（原文） | 我们阶段 2 对应 | 差异（= 论文增量） |
|---|---|---|
| 结构化动作先验 ā 来自 AIT（Action Imagination Tokens，噪声初始化、经 Video DiT 与首帧视觉交互学习得到，ℒ_AIT 监督） | ā = E·U_do，E=Q̃·V 根因脉冲重传播（W3 条件化 (V,U)），**闭式、无学习** | 先验来源：学习式 5B DiT tokens vs 闭式因果算子（~0 参数） |
| 特权信息蒸馏（教师看全未来帧、学生只看首帧，ℒ_dist 对齐） | 无对应——我们因果层只吃状态不吃像素，未来信息经目标轨迹 U_do 显式注入 | 我们不需要特权教师：未来由命令流显式给出（任务定义差异） |
| σ_r 重加噪：`a^init_{τ_r} = (1−σ_r)sg(ā) + σ_r ε`，σ_r = τ_r/t_max | 预注册 σ_r = 0.5 重加噪，同式 | 相同机制；σ_r 取值固定 0.5（预注册），OSWAM 作为超参 |
| 一步去噪：`â = a^init − σ_r·v̂_act`，训练目标 σ_r⁻¹(a^init − a_gt) | 一步流匹配修正器（三先验共用同一小网络，2403 参数级） | 修正器规模：我们 ~2.4k 参数（CPU 0.05–0.24 ms），OSWAM 为 Action DiT（5B 权重插值） |
| 骨干：Wan2.2-5B 视频 DiT + LoRA；领域：NAVSIM 驾驶 + RoboTwin 2.0 | 领域：欠驱动四旋翼+6-DoF 臂（90° 安装），28 通道状态 | 领域增量：空中机械臂欠驱动动力学（AIR-VLA 证实的 dynamics gap） |
| 延迟：40 ms（RTX 5090 编译推理） | 预注册门槛 40–140 ms（CPU p99，同量级要求） | 我们 CPU 口径更弱硬件；对比表须注明硬件口径 |

**一句话定位**：我们的工作 = OSWAM 配方在**控制域状态空间**的实例化，且把「学习式 imagination tokens」替换为「闭式因果先验」——论文的核心实验假设（因果先验 ≥ 学习先验 AIT）正是 OSWAM 论文没做过的消融（OSWAM 只比较 imagination tokens vs 纯噪声，未比较闭式先验 vs 学习先验）。

## §3 Baseline 清单

### A. OSWAM 及其 WAM 家族（一步/少步动作生成，最核心对照）

| # | arXiv ID | 标题 | 机构/作者 | 时间/状态 | 一句话 | 对照要点 |
|---|---|---|---|---|---|---|
| A1 | [2610.35850](https://arxiv.org/abs/2610.35850) | OSWAM: An Effective World Action Model with One-Step Action Generation | 港理工 VCLab（Guowen Zhang, Lei Zhang 等） | 2026-10-26 | 结构化 imagination tokens 作先验 + 特权蒸馏 → 一步动作生成；3× 加速，40ms RTX5090 | **配方同源，必引**。见 §2 映射表；其消融缺「闭式先验 vs 学习先验」= 我们的空位 |
| A2 | [2603.16666](https://arxiv.org/abs/2603.16666) | Fast-WAM: Do WAMs Need Test-time Future Imagination? | 清华/上海 AI Lab？（Tianyuan Yuan, Hang Zhao 等） | 2026-03 | direct-policy 范式：视频只作训练信号，测试不rollout；190ms 实时 | OSWAM 的直接上游；「video co-training 的价值在表征不在 rollout」与「因果层只吃状态」哲学呼应 |
| A3 | [2608.07468](https://arxiv.org/abs/2608.07468) | SimWAM: A Simple World Action Model for E2E AD | Zongchuang Zhao, Xiang Bai 等 | 2026-08 | 视频专家 + **轻量动作专家联合流匹配**（isolated attention mask）；91.9 PDMS NAVSIM | 「流匹配动作专家」术语出处之一；对照我们修正器的专家定位 |
| A4 | [2606.05254](https://arxiv.org/abs/2606.05254) | Flash-WAM: Modality-Aware Distillation for WAMs | Arman Akbari 等 | 2026-06 | 模态感知一致性蒸馏压缩到每模态一步；8.1s→348ms（23×） | 少步技术位：蒸馏路线 vs 我们的先验初始化路线（正交，可并列） |
| A5 | [2606.08242](https://arxiv.org/abs/2606.08242) | Light-WAM: Efficient WAMs with State-Fusion Action Decoding | Ziang Li 等 | 2026-06 | **StateFusionActionExpert 单前向解码**，无生成式动作专家；72ms、0.44B | 「动作专家」术语直接出处；它放弃生成式=承认一步回归的代价（RoboTwin 变弱），反衬先验+修正的必要性 |
| A6 | [2610.02054](https://arxiv.org/abs/2610.02054) | UniWAM: Unified World-Action Model | Wenxuan Song 等 | 2026-10 | **history-conditioned flow matching：用动作历史编码初始化动作生成**，大幅减少去噪步数 | **与我们先验初始化同构度最高**：它用历史动作当先验，我们用因果根因脉冲当先验；必须并列引用 |
| A7 | [2606.20781](https://arxiv.org/abs/2606.20781) | World Action Models: A Survey | Qiuhong Shen, Xinchao Wang 等 | 2026-06 | WAM 领域统一定义与解剖（57 页） | Related Work 框架引用；其「generate less of the future」趋势论述直接支持我们状态空间路线 |
| A8 | [2607.00836](https://arxiv.org/abs/2607.00836) | From World Models to World Action Models: A Concise Tutorial | — | 2026-07 | imagine-then-execute vs direct-policy 范式教程 | 方法节背景引用 |

### B. 一步/少步流匹配动作生成（非 WAM 技术位）

| # | arXiv ID | 标题 | 时间/状态 | 一句话 | 对照要点 |
|---|---|---|---|---|---|
| B1 | [2606.05737](https://arxiv.org/abs/2606.05737) | Let It Be Simple: One-Step Action Generation for VLAs | 2026-06（v3 2026-10） | 仅把训练时间步分布偏向噪声端，标准 FM 即可一步；理论 R_v(t,c) + Jacobian 奇异值分析 | **最大威胁/最大盟友**：证明一步 FM 不需要先验（与 W7 噪声修正器 0.818 一致）。论文必须引它并正面切割：我们的假设不是「一步需要先验」，而是「闭式先验 ≥ 学习先验」+ 结构化收益 |
| B2 | [2603.09415](https://arxiv.org/abs/2603.09415) | From Flow to One Step: IMLE-based Distribution Distillation | 2026-03（8 页，疑似 RSS/CoRL 投稿） | CFM 专家 → IMLE 一步学生，双向 Chamfer 保多模态 | 「流匹配动作专家蒸馏成一步学生」= 我们修正器训练的可选对照技术 |
| B3 | [2507.10543](https://arxiv.org/abs/2507.10543) | MP1: MeanFlow Tames Policy Learning in 1-step | AAAI 2026 | MeanFlow 一步策略 | 一步策略线引用 |
| B4 | [2510.26670](https://arxiv.org/abs/2510.26670) | Hybrid Consistency Policy | 2025-10（IEEE 收录） | 短随机前缀 + 一步一致性跳变；25 SDE 步 ≈ 80 步 DDPM | 少步 trade-off 线；其「switch time」思想与我们的 σ_r 重加噪点对称 |
| B5 | [2405.07503](https://arxiv.org/abs/2405.07503) | Consistency Policy（Prasad et al.） | RSS 2024 | 一致性蒸馏：Diffusion Policy 一步化，10× 加速 | 少步基线经典；与我们的修正器同为「小网一步」但无结构化先验 |
| B6 | [2108.01073](https://arxiv.org/abs/2108.01073) | SDEdit: Guided Image Synthesis/Editing with SDEs | ICLR 2022 | 结构化输入 + 重加噪 + 一步/几步去噪的**范式起源** | σ_r=0.5 重加噪步骤的正统引用（比 OSWAM 更早的机制出处） |

### C. 因果先验动作生成 / 因果 WAM

| # | arXiv ID | 标题 | 时间 | 一句话 | 对照要点 |
|---|---|---|---|---|---|
| C1 | [2610.14720](https://arxiv.org/abs/2610.14720) | CAG-WAM: Causal Action-Gain World Action Models | 2026-10 | SCM 刻画动作诱导 vs 环境驱动变化，后门调整得「因果动作增益」CAG，GRPO 训练+推理修正 | 因果进 WAM 的 2026 代表；但它**学习** SCM 与增益，我们闭式因果图直接当先验——差异即卖点 |
| C2 | [2608.10232](https://arxiv.org/abs/2608.10232) | FACT: Failure-Aware Causal Training for WAMs | 2026-08（UCSD Xiaolong Wang 组合作） | 动作条件化未来预测 + 失败数据监督，减成功偏差幻觉 | 因果 WAM 训练线引用；其「bad actions 也是有效训练目标」与我们的诚实负结果理念相合 |
| C3 | — | AIT 术语澄清 | — | OSWAM 的 **A**ction **I**magination **T**okens = 学习式动作先验 | W7 预注册的「学习先验（对照 AIT）」即 OSWAM AIT 的微型控制域版本（~2.7k 参数）；Bharadhwaj 2023「Action Inference Transformer」在 arXiv 标题/全文检索 0 命中，若 Chief 所指是后者请给出处，我补检 |

### D. 空中机械臂 VLA / 无人机 WAM（领域占位）

| # | arXiv ID | 标题 | 时间/状态 | 一句话 | 对照要点 |
|---|---|---|---|---|---|
| D1 | [2601.21602](https://arxiv.org/abs/2601.21602) | AIR-VLA: Vision-Language-Action Systems for Aerial Manipulation | ICML 2026 poster（中科院自动化所 Jianli Sun, Yisheng Lv, Yonglin Tian 等） | 首个空中机械臂 VLA benchmark：物理仿真 + 3000 条遥操作演示，系统评估主流 VLA/VLM | 领域动机引用；**不能声称首个 benchmark**；我们与其互补（像素 VLA vs 状态空间因果先验） |
| D2 | [2603.25038](https://arxiv.org/abs/2603.25038) | π, But Make It Fly: Physics-Guided Transfer of VLA to Aerial Manipulation | 2026-03（Stanford Mac Schwager 等） | π0 迁移空中：动力学差（dynamics gap）+ Payload-Aware Guidance 注入流匹配采样 + GS 合成数据；460 次真机 | **最相关领域文献**：它用推理期物理引导注入流匹配（23%→50% 抓取），我们用因果先验初始化——直接对照行 |
| D3 | [2609.33148](https://arxiv.org/abs/2609.33148) | DroneWAM: Efficient WAM for Drone Visual Navigation | 2026-09 | JEPA 表征 + 自适应 rollout；DroneNav-6D 数据集含风扰 | 无人机 WAM 近邻；其状态化（非像素生成）取向与我们一致 |
| D4 | [2609.39763](https://arxiv.org/abs/2609.39763) | DiffWAM: Navigation WAM（UAV） | 2026-09 | 预测表征直接换轨迹，无未来视频解码；Jetson 1.08s | 边缘部署口径引用 |

### E. 流匹配/扩散动作基线（经典，必引）

| # | arXiv ID | 标题 | 时间/状态 | 对照要点 |
|---|---|---|---|---|
| E1 | [2410.24164](https://arxiv.org/abs/2410.24164) | π0: A Vision-Language-Action Flow Model | RSS 2025（Physical Intelligence） | 流匹配 VLA 基准；AIR-VLA/π But Make It Fly 的共同底座 |
| E2 | [2303.04137](https://arxiv.org/abs/2303.04137) | Diffusion Policy | RSS 2023 | 扩散动作生成起源；多步去噪 = 我们要压缩的对象 |
| E3 | [2409.04576](https://arxiv.org/abs/2409.04576) | ActionFlow: Equivariant Flow Matching Policies | RSS 2024 | 流匹配策略的对称性版本 |
| E4 | [2210.02747](https://arxiv.org/abs/2210.02747) | Flow Matching for Generative Modeling | ICLR 2023 | FM 原著（修正器训练目标的理论底座） |
| E5 | [2209.03003](https://arxiv.org/abs/2209.03003) | Flow Straight and Fast（Rectified Flow） | ICLR 2023 | 一步 Euler 可行性的理论源头（straight paths） |

## §4 对照要点（论文 Related Work + 实验表使用）

1. **vs OSWAM（A1）**：同配方不同先验。OSWAM 只证明「学习式结构化先验 > 纯噪声」，未做「闭式先验 vs 学习先验」；我们的 2.1 正是这个消融。写「OSWAM 配方的控制域最小实现，先验换为闭式因果算子」；诚实注明不声称复现 OSWAM（5B 骨干），只复现配方机制（Eq. 5+6）。
2. **vs UniWAM（A6）**：先验初始化思想同构但来源不同（历史动作编码 vs 因果根因脉冲）。并列引用，声称「闭式因果先验免于动作历史依赖」。
3. **vs Let It Be Simple（B1）**：必须引，且在正文声明其结论与 W7 负结果一致；切割点=「先验结构化收益」而非「一步可行性」。若 2.1 因果先验仍未 ≥ 学习先验，按预注册退路转 W3/W4 结构证据链（预注册已有）。
4. **vs π But Make It Fly（D2）**：同为「物理注入流匹配」但注入点不同（他们=采样期 Payload-Aware Guidance 引导；我们=初始化期因果先验）。这可以写成领域内的两个互补机制，是我们的直接对照组。
5. **vs AIR-VLA（D1）**：引用其「浮基动力学+强耦合+长程任务」挑战清单作动机；避免声称 benchmark 首发性。
6. **vs CAG-WAM（C1）/FACT（C2）**：因果 WAM 是 2026 活跃方向（学习式因果），我们闭式因果图的先验化与之互补；引用避免「把因果进 WAM」说成我们首创。
7. **延迟口径对照（2.2 表）**：OSWAM 40ms（RTX 5090）、Fast-WAM 190ms、Light-WAM 72ms（GPU）、Flash-WAM 348ms（L40S）；我们预注册门槛 40–140ms 为 **CPU p99**。对照表必须分行注明硬件与统计口径，否则审稿人会打延迟不可比。
8. **术语对齐**：「流匹配动作专家」= Light-WAM 的 StateFusionActionExpert / SimWAM 的 lightweight action expert 谱系；我们的修正器是 ~2.4k 参数的微型动作专家——论文用「corrector / action expert」双词注明。

## §5 对 2.2 三对照实验的文献口径建议

- 三行 = 因果先验 / 学习先验（AIT 式）/ 纯噪声，同 σ_r、同修正器（预注册已冻结）；表列：成功率（或 ΔR²）、延迟 p50/p99（CPU）、参数量。
- 每行挂文献锚：因果行 ↔ OSWAM A1（先验初始化）、学习行 ↔ UniWAM A6（历史/学习先验）、噪声行 ↔ Let It Be Simple B1（一步 FM 上界）。这样三行不再是「自家消融」而是「三条文献线的控制域会师」。
- 成功率列在 2.2 需按抓取/悬停任务口径（阶段 0/1 已有 schema）；延迟列与 §4.7 硬件口径对齐。

## §6 诚实边界与风险清单

- 除 OSWAM 外均为摘要级判断；精读后对照要点可能微调。
- OSWAM 论文 2026-10-26 才挂出（无 venue），引用时注明 preprint；若撞车审稿（同一配方），我们的增量必须靠「闭式因果先验 + 欠驱动空域 + 结构证据链」立住。
- Let It Be Simple（B1）可能被审稿人用来否定「先验必要性」——按 §4.3 切割，不硬辩「一步需要先验」。
- W7 旧负结果（0.695 < 0.799）是阶段 2 出发点，不得改写为收益（铁律）；本文件所有引用保持该口径。
- 「AIT」在 OSWAM 语境 = Action Imagination Tokens；W7 的「AIT 式学习先验」沿用此义。Bharadhwaj 式「Action Inference Transformer」检索 0 命中，术语歧义需 Chief 拍板。

## §7 来源 URL

学术主源（arXiv，全部可下载 PDF）：
- OSWAM https://arxiv.org/abs/2610.35850（全文精读：ar5iv https://ar5iv.labs.arxiv.org/html/2610.35850）
- AIR-VLA https://arxiv.org/abs/2601.21602（ICML 2026 https://icml.cc/virtual/2026/poster/64411）
- 其余见 §3 各行内链接（26 篇）。

次级来源（中文社区，仅风向不作学术引用）：
- 知乎·清华 AIR Zeva 具身 In-Context Causal Learning https://zhuanlan.zhihu.com/p/2078102954322745296
- 知乎·清华 AIR Zeva（另一篇） https://zhuanlan.zhihu.com/p/2096557657222132537

## §8 待补项（下轮）

- Joint-WAM / inverse-dynamics WAM 精确 ID：OSWAM 分类法术语，代表作为 DreamWAM（2608.04996）/ Rolling-WAM（2609.30247），正式引用前从 OSWAM bib [12][16] 精取；
- 公众号原文（如「自进化WAM」系列）精读并归档链接；
- OSWAM 之外 5 篇核心文献（B1/B2/D1/D2/C1）全文精读 → 逐篇一页纸笔记；
- PDF 下载状态见 `pdfs\` 目录（16 篇，含校验）。
