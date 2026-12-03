# 阶段 2 改论点文献：闭环流匹配修正器 + 因果先验正则（robot learning 版 baseline）

> 检索人：Searcher　检索日期：2026-11-07 13:1x–13:4x（方向 2 改论点后的第二轮检索）
> 口径：arXiv API + web 交叉验证 + 爱丁堡研究门户核对 venue；摘要级覆盖，逐篇精读待补。
> 本文件为新交付（与上份 OSWAM 版文档并存，不覆盖）；PDF 存 `pdfs_robot_learning\`（下载中，本文件发布时以清单为准）。

---

## §0 检索口径

- **目标**：服务改论点后的 2.4（闭环可训练流匹配修正器，解决一步无恢复）与 2.5（因果先验作正则消融），并给 CoRL/L4DC 投稿定位。
- **检索词**：closed-loop / online flow matching policy、diffusion DAgger、action prior regularization、physics-informed flow matching、action chunking replanning、one-step flow matching、CoRL 2026。
- **筛选**：四大轴各取代表性文献（闭环执行机制 / 闭环训练口径 / 动作先验正则 / 物理因果先验注入），共 40+ 篇，标注 venue 与时间。

## §1 定位三句话（先读这个）

1. **2.4 的地图已很拥挤，但空位清晰**：2026 年「闭环/滚动生成式策略」井喷——REACT（CoRL'26 Spotlight，滚动去噪）、VLA-Corrector（检测-修正）、CA³C（世界模型判重规划时机）、DVAC/BID/EAPN/ReEnvision（chunk 执行 vs 恢复）、AdaWorldPolicy（在线自适应）。**但它们几乎全是推理期机制 + 冻结骨干**；训练期闭环数据聚合只有 DAgger 系（Diff-DAgger/DMD/DRIFT-DAgger）在做，且不涉及流匹配恢复语义。我们的空位 = **可训练的闭环流匹配修正器（闭环实测语料重训 + 漂移恢复目标），且域为欠驱动空中机械臂**——与 REACT 正交（它滚动精炼冻结模型，我们训练修正器）。
2. **「一步」作为卖点已被两篇文献封死**：Let It Be Simple（2606.05737，理论 R_v(t,c)）+ **When One Step Is Enough（2610.30735，CoRL 2026 接收，六个 VLA 实证一步≈多步）**。论文绝不能主张「我们做到了一步」；主张必须是「一步修正器 + 闭环训练获得**恢复能力**」——他们测的是 open-loop 成功率，不测漂移恢复（我们的 2.4 门槛恰是后者，预注册指标须含恢复率）。
3. **「因果先验作正则」有理论与机制双锚**：理论锚 = Kunkel et al.（2610.15689）「显式惩罚何时改进流匹配」——正则收益 = 方差下降 − 偏差平方上升，与样本量/先验准确度/惩罚权重相关，这正是 2.5 消融要量化的东西。机制锚 = 物理先验注入生成式策略的三条谱系：采样期投影（PhysDiff/PGDP）、源分布修改（SGFM = 我们的旧配方）、损失正则（PG-CFM/Kunkel）——新论点落在「损失正则 + 源分布偏置」，且先验是**闭式因果图**（0 参数，全部对照都是学习式先验）。

## §2 Baseline 清单

### A. 闭环/滚动流匹配与扩散执行（2.4 技术对照，按接近度排序）

| # | ID | 标题 | venue/时间 | 一句话 | 对照要点 |
|---|---|---|---|---|---|
| A1 | [2610.12007](https://arxiv.org/abs/2610.12007) | REACT: Rolling Denoising and Dual Decoupling for Reactive Robot Control with VLA | **CoRL 2026 Spotlight** | 持久动作缓冲 + 错峰流时间步，每个动作在多个观测下反复精炼；dual decoupling 高频流式执行 | **头号对照**。它是推理期滚动精炼冻结模型；我们是训练期闭环修正器。论文必须显式区分，否则被判「复现 REACT」 |
| A2 | [2607.01804](https://arxiv.org/abs/2607.01804) | VLA-Corrector: Lightweight Detect-and-Correct Inference | 2026-07 | 潜空间视觉监控检测漂移 → 截断 stale chunk → 在线梯度引导重规划；冻结骨干 | 「Corrector」命名近撞。差异：它冻结 VLA、像素监控；我们修正器可训练、状态空间监控（ρ 监控器已验收，可顶替其 LVM 角色） |
| A3 | [2602.20057](https://arxiv.org/abs/2602.20057) | AdaWorldPolicy: World-Model-Driven Diffusion Policy with Online Adaptive Learning | 2026-02 | 世界模型+动作专家+力预测三模块（全部 FM DiT）互连，AdaOL 在「动作生成/未来想象」两模式间切换做在线自适应 | 与我们整合管线 v2（FIR/ρ/修正器三组件）结构同构——论文可把 v2 的修正器升级故事直接对标它；差异=我们因果层闭式、小模型 |
| A4 | [2610.07949](https://arxiv.org/abs/2610.07949) | CA³C: Consequence-Aware Adaptive Action Chunking | 2026-10 | 用动作条件世界模型想象多候选的未来，贝叶斯变点推断决定执行多少步再重规划；不重训策略 | 它用世界模型判「何时 replan」；我们用世界模型（因果先验）做训练正则——同素材不同用法，可在相关工作中互引 |
| A5 | [2606.03847](https://arxiv.org/abs/2606.03847) | DVAC: Denoising-Variance Adaptive Chunking | 2026-06 | 去噪末端干净动作估计的方差=任务相位信号，低方差前缀执行、高方差前重规划；π0.5 上 LIBERO 94.75→98.00 | 与 A4 同族（自适应 chunk）；其「去噪信号自带信息」的观点支持修正器可解释性叙事 |
| A6 | [2408.17355](https://arxiv.org/abs/2408.17355) | BID: Bidirectional Decoding | 2024-08 | chunking 的收益（时域依赖）vs 代价（反应性）解剖 + 双向解码权衡 | 引用其「chunking 收益-代价」分析框架，作为 2.4 动机的理论铺垫 |
| A7 | [2610.06090](https://arxiv.org/abs/2610.06090) | EAPN: Execution-Aligned Progressive Noise | 2026-10 | 跨 chunk 传播共享噪声轨迹并与实际执行位移对齐，避免重规划的模式跳变 | 重规划连续性问题；若 2.4 用「修正器+重规划」，其噪声对齐技巧是可选组件 |
| A8 | [2610.17977](https://arxiv.org/abs/2610.17977) | ReEnvision: Future-Guided Selective Action Repair | 2026-10 | 执行反馈更新联合未来-动作信念，只修受影响动作、保留有效动作；CALVIN 88.8% | 「选择性修复」= 修正器的最小干预哲学，与我们的修正器（只修 Δ）对齐 |
| A9 | [2609.30247](https://arxiv.org/abs/2609.30247) | Rolling-WAM: WAMs with Rolling Imagination | 2026-09 | 联合去噪摊到连续重规划周期，滑窗错峰噪声，4.5× 稳态重规划加速 | WAM 版滚动去噪（REACT 的近亲） |
| A10 | [2606.29936](https://arxiv.org/abs/2606.29936) | OpenSPM: Closed-Loop High-Frequency FM Action Generation | 2026-06 | 空间位姿记忆 + 轻量条件 FM + **终端残差修正**抑制误差累积；1033 Hz | 「残差修正抑制累积误差」与我们修正器定位一致；注意其修正也是推理期 |
| A11 | [2610.12407](https://arxiv.org/abs/2610.12407) | LeWAM (JEPA WAM with Diffusion-Steering MPC) | 2026-10 | 闭环评测与 FM 策略持平；**在策略头噪声空间里规划**比采样原始动作更稳 | 「噪声空间规划」与 SGFM/我们先验初始化的代数呼应 |
| A12 | [2605.14832](https://arxiv.org/abs/2605.14832) | Direct Control Policies with Flow Matching for AD | ITSC 2026 | 少步 ODE 积分实时闭环重规划，OOD 场景平稳退化（平滑向量场论据） | FM 闭环稳健性的外部证据 |
| A13 | [2607.06957](https://arxiv.org/abs/2607.06957) | Flow-ERD: Entropy-Regularized Distillation | RA-L 2026 | 熵正则逆 KL 微调闭环 rollout 分布，缓解闭环协变量偏移 | **闭环训练目标设计**的参考（把闭环分布匹配进损失） |
| A14 | [2610.40210](https://arxiv.org/abs/2610.40210) | AcrossDEX 1.0 | 2026-10 | 「用上一计划约束重规划」改善生成式策略连续执行 | 重规划连续性证据 |

### B. 闭环数据聚合/在线模仿（2.4 训练口径）

| # | ID | 标题 | venue/时间 | 对照要点 |
|---|---|---|---|---|
| B1 | [1011.0686](https://arxiv.org/abs/1011.0686) | A Reduction of Imitation Learning…（DAgger） | AISTATS 2011 | 闭环数据聚合经典；2.4「闭环实测语料重训」的正统出处（用户已授权此重训） |
| B2 | [2410.14868](https://arxiv.org/abs/2410.14868) | Diff-DAgger: Uncertainty Estimation with Diffusion Policy | ICRA 2025 | robot-gated DAgger + 扩散策略不确定度门控（失败预测 +39%、完成率 +20.6%）；其不确定度门控可直接搬给 FM 修正器 |
| B3 | [2402.17768](https://arxiv.org/abs/2402.17768) | Diffusion Meets DAgger (DMD) | RSS 2024 | 用扩散合成 OOD 状态替代真机采集——**与我们的 0.4 域随机化语料同思路**，已有资产可直接对照 |
| B4 | [2502.03822](https://arxiv.org/abs/2502.03822) | DRIFT-DAgger: Dynamic Rank Adjustment | RSS 2025 | 离线→在线无缝切换的 DAgger，样本效率+训练速度；小修正器在线训练的成本口径参考 |
| B5 | [2609.30462](https://arxiv.org/abs/2609.30462) | Policy-Calibrated DAgger | ICRA 2027 审稿中 | 用策略自身预测分布离线标定噪声注入，免噪声扫描；闭环训练数据合成技巧 |
| B6 | [2506.00098](https://arxiv.org/abs/2506.00098) | Interactive IL for Dexterous Manipulation: Survey | Frontiers 2025 | 交互式模仿学习综述；2.4 相关工作框架引用 |

### C. 动作先验 / 训练期正则（2.5 的 RL/BC 侧）

| # | ID | 标题 | venue/时间 | 对照要点 |
|---|---|---|---|---|
| C1 | [2101.04178](https://arxiv.org/abs/2101.04178) | Action Priors for Large Action Spaces | AAMAS 2021 | 「action prior」术语的机器人学出处（历史任务策略作先验） |
| C2 | [2010.11944](https://arxiv.org/abs/2010.11944) | SPiRL: Accelerating RL with Learned Skill Priors | CoRL 2020 | 技能先验引导下游学习；先验作探索偏差的经典 |
| C3 | [2010.14274](https://arxiv.org/abs/2010.14274) | Behavior Priors for Efficient RL | JMLR 投稿 | 行为先验结构化注入 RL |
| C4 | [2505.10022](https://arxiv.org/abs/2505.10022) | APEX: Action Priors enable Efficient eXploration | Humanoids 2026 | **衰减动作先验**：训练早期把探索拉向演示，随后衰减到零、部署即纯策略——「先验作训练期正则」的最干净实现，2.5 消融可直接对照（不衰减 vs 衰减） |
| C5 | [2409.01427](https://arxiv.org/abs/2409.01427) | PPO-DAP: PPO with Diffusion Action Prior | 2024-09 | 扩散动作先验 + 低权模仿损失/软 KL 正则；dual-proximal 分析 + 一步性能下界——先验作正则的两种接线法（模仿损失 vs KL），2.5 可分别对照 |
| C6 | [2606.26095](https://arxiv.org/abs/2606.26095) | Learning Action Priors for Cross-embodiment Manipulation | 2026-06 | **流匹配动作模块**先在无条件动作轨迹上学时域结构，再蒸馏进 VLA——FM 动作先验的预训练法；数据稀缺任务增益大 |
| C7 | [2610.03391](https://arxiv.org/abs/2610.03391) | NAVA-WAM: Native Action-Prior Learning from Videos | 2026-10 | 从无动作标注视频直接预训练动作先验；动作标签效率 | 先验学自无标注数据 vs 我们闭式先验零数据 |
| C8 | [2503.09423](https://arxiv.org/abs/2503.09423) | A²: Aligning Unconditioned Action Prior | T-ASE + CoRL'25 GenPriors Workshop | 无条件动作先验与 3D 视觉语言先验对齐，少数据+零样本 | CoRL GenPriors workshop 系引用 |
| C9 | [1703.04070](https://arxiv.org/abs/1703.04070) | Prediction and Control with Temporal Segment Models | ICML 2017 | 潜动作先验 + 分段动力学模型（先验-模型共训的远古出处） |

### D. 物理/因果先验注入生成式策略（2.5 机制对照）

| # | ID | 标题 | venue/时间 | 对照要点 |
|---|---|---|---|---|
| D1 | [2212.02500](https://arxiv.org/abs/2212.02500) | PhysDiff: Physics-Guided Human Motion Diffusion | ICCV 2023 Oral | 采样期「物理投影」把去噪结果拉回物理可行域——先验当硬约束的范式 | 机制 A（采样期投影）；我们走正则路线，文献里并列三机制 |
| D2 | —（IEEE 11553392，arXiv ID 待补） | PGDP: Physics-Guided Diffusion Policy for Multi-Rate Control in Contact-Rich Manipulation | IEEE 2026 | 物理引导扩散策略做多速率接触富集控制 | 控制域的 PhysDiff 近亲；先验注入机器人的直接前例 |
| D3 | [2508.14807](https://arxiv.org/abs/2508.14807) | SGFM: Source-Guided Flow Matching | 2025-08 | 不改向量场、改**源分布**实现引导；有 Wasserstein 界 | 机制 B（源分布修改）——我们的旧配方（先验重加噪初始化）就是 SGFM 实例；新论点转正则后，SGFM 是「先验参与生成」的理论底座 |
| D4 | [2602.17477](https://arxiv.org/abs/2602.17477) | VGB-DM: Variational Grey-Box Dynamics Matching | AISTATS 2026 | 灰盒：物理 ODE 模型以**物理信息先验**嵌入 FM 的潜变量——先验在生成模型内的结构化注入 | 与「因果图作 FM 潜先验」最接近的灰盒范例 |
| D5 | [2609.15536](https://arxiv.org/abs/2609.15536) | PG-CFM + ERFM: Physics-Guided CFM with Energy Regularization | 2026-09 | 沿生成轨迹的强形式 PDE 残差正则 + 能量重加权（等价于教师诱导的重加权分布下的 FM） | 机制 C（损失正则）的代表 + 「正则=重加权」的分布解释 |
| D6 | [2610.15689](https://arxiv.org/abs/2610.15689) | **When do explicit penalties improve flow matching?** | 2026-10 | 理论：惩罚改善精度 ⟺ 方差降幅 > 偏差平方增幅；给出依赖样本量/模型类/噪声调度/惩罚权的公式 | **2.5 的理论锚，必引**。消融设计应预注册样本量档与先验误差档，按此公式预期正/负结果区 |
| D7 | [2608.12308](https://arxiv.org/abs/2608.12308) | DreamFly: Causal Memory + Receding-Horizon Diffusion Planning for Aerial VLN | 2026-08 | 因果对齐历史记忆（只吃过去、防未来泄漏）+ plan-K-execute-1 闭环 | 空域 + 「因果」+ 扩散规划的组合先例；注意其「因果」=时序对齐，非结构因果图 |

### E. 「一步可行性已关闭」论据组（保护新论点，必引）

| # | ID | 标题 | venue/时间 | 对照要点 |
|---|---|---|---|---|
| E1 | [2606.05737](https://arxiv.org/abs/2606.05737) | Let It Be Simple: One-Step Action Generation for VLAs | 2026-06 | 时间步分布偏噪声端即可一步；理论 R_v(t,c) + Jacobian 奇异值 | 一步可行的理论证明（上份文档已列，此处归入论据组） |
| E2 | [2610.30735](https://arxiv.org/abs/2610.30735) | **When One Step Is Enough** | **CoRL 2026** | 六 VLA 实证：多步积分对一步几乎无一致增益（大模型充分训练时） | 与 E1 合流封死「一步」卖点；论文必须引用并主张「恢复能力」而非「步数」 |
| E3 | [2505.01179](https://arxiv.org/abs/2505.01179) | Fast Flow-based Visuomotor Policies via Conditional OT Couplings | **CoRL 2025**（爱丁堡门户已核） | 条件 OT 耦合拉直流，1-2 步高质量动作，4% 成功率↑ + 10× 加速 | 少步 FM 的 CoRL 先例；会场标定 |
| E4 | [2609.21216](https://arxiv.org/abs/2609.21216) | Coda: Fewer Steps, Better Actions | 2026-09 | 冻结策略 + 学习式**端点修正器**（只训修正器）：5 步 71.64→74.68%，2 步 2.12× 加速 | **「修正器有价值」的外部直接证据**——但它的修正器不做闭环恢复，我们做（差异点） |
| E5 | [2609.24155](https://arxiv.org/abs/2609.24155) | SlotFlow: Object-Centric Conditioning for Visuomotor FM | **CoRL 2026** | A2A 历史动作先验初始化 + 对象中心条件化；先验互补而非替代 | 「历史动作先验初始化」已成 CoRL 主流（与 UniWAM 同族）；我们转向「先验作正则」正是避开这条拥挤线 |
| E6 | [2603.09415](https://arxiv.org/abs/2603.09415) / [2507.10543](https://arxiv.org/abs/2507.10543) / [2510.26670](https://arxiv.org/abs/2510.26670) / [2405.07503](https://arxiv.org/abs/2405.07503) | Flow2One / MP1 / HCP / Consistency Policy | — | 上份文档已列；少步/一步技术位，此处归入论据组 |

### F. 会场标定（CoRL / L4DC / RSS）

- **CoRL 2026**（第 10 届）接收样例即本清单：REACT（Spotlight）、When One Step Is Enough、SlotFlow——「闭环 FM/一步 FM」是 CoRL 2026 主旋律，我们的论文与之同频。
- **CoRL 2025**：fast flow-based visuomotor（2505.01179，PMLR 1-21）——少步 FM 已有先例。
- **RSS**：DMD（2024）、DRIFT-DAgger（2025）、Diffusion Policy（2023）——闭环 IL 传统线。
- **L4DC 2026**：USC 承办（2026-06，据 USC Viterbi 新闻）；本次未枚举其接收清单。我们的欠驱动动力学 + 漂移恢复评估有 L4DC 气质，但该文献线主流在 CoRL/RSS；建议主投 CoRL 2027（或 RSS 2026/2027），L4DC 作备选，届时单独检索其接收风格。

## §3 对照要点（2.4 / 2.5 分列）

**2.4（闭环可训练修正器）**：
1. vs REACT/A2/A10：全部推理期滚动/检测-修正、冻结骨干；我们=训练期闭环修正器。一句话切割：「他们让冻结模型多看几次观测；我们让修正器学会从漂移中恢复」。
2. vs DAgger 系：Diff-DAgger 的不确定度门控、DMD 的合成 OOD 状态、DRIFT 的离线→在线滑轨，三条技术都可直接搬进 2.4 协议（且 0.4 域随机化语料就是现成的 DMD 式资产）。
3. vs AdaWorldPolicy：结构同构（世界模型+专家+在线），差异=规模与域（它像素大模型桌面任务；我们状态空间小模型欠驱动空域）——整合管线 v1/v2 的故事可写成「对 AdaWorldPolicy 范式的控制域最小实例」。
4. 恢复指标口径：预注册必须含「漂移注入 → 恢复成功/时间」指标；E2 的 open-loop 成功率口径不含恢复，这是我们的差异化指标空间。

**2.5（因果先验作正则）**：
1. 理论判据（D6 Kunkel）：正则赚 ⟺ 方差降 > 偏差²增；样本越少、先验越准越赚。→ 消融预注册「样本量档 × 先验权重档」，并预期小样本端因果先验赢、大样本端打平——这是可证伪且可解释的实验设计。
2. 接线法对照（C5 PPO-DAP）：先验正则有两种接线——低权模仿损失（先验当软目标）与软 KL（先验当分布锚）；2.5 建议两接线各一臂。
3. 机制定位（D1/D3/D5）：采样期投影（硬约束）、源分布修改（初始化）、损失正则（软引导）三机制并列写清，我们落在「损失正则 +（可选）源偏置」；SGFM 是我们的旧配方（2.1/2.2 已证伪其独占性），新论点下先验不初始化、只正则。
4. 与学习式先验的差异：C1-C3/C6/C7 全部是学习式先验（行为/技能/动作轨迹），我们=闭式因果图（W3 条件化 (V,U)、0 参数）——「先验本身免训练」是可解释性/样本效率叙事，与 D4（灰盒物理先验）同哲学、但比它更结构化。
5. 正则的评估维度（2.5 门槛建议）：数据效率（同成功率所需演示/语料量）、鲁棒性（域随机化/风扰下成功率）、可解释性（修正器输出的结构一致性——DVAC 的「去噪信号含相位信息」可借鉴为可解释指标）。

## §4 空位论证（novelty positioning）

1. **训练期闭环 FM 修正器**：A 组证明「闭环执行」拥挤，B 组证明「闭环训练」只到 DAgger 为止——「用闭环实测语料重训流匹配修正器、以漂移恢复为目标函数」在清单内无人占位。且用户授权（重训修正器、先验/E2 算子/上游冻结）使这成为团队可执行路线。
2. **闭式因果先验作 FM 训练正则**：D 组三机制谱系里，正则路线（D5/D6）只做过 PDE/物理先验，从未做过「闭式结构因果图先验」；C 组先验全是学习式。CAG-WAM/FACT（上份文档）学因果，我们闭式因果——这个格子是空的。
3. **领域组合**：DreamFly（空中 VLN）、DroneWAM/DiffWAM（无人机导航）、AIR-VLA/π But Make It Fly（空中机械臂 VLA）均未做「状态空间闭环流匹配修正器 + 因果正则」；AIR-VLA 的 dynamics gap 论述可直接引用为动机。
4. **已有资产联动**：E3 ρ 监控（已验收）可顶替 VLA-Corrector 的 LVM 检测器角色；0.4 域随机化语料 ↔ DMD 合成 OOD；管线 v2 修正器扁平负结果（−2.9~−7.4）变成「推理期共享修正器不闭环训练→失败」的**论证证据**（负结果转论点，不是转收益）。

## §5 诚实边界与风险

- 命名近撞：REACT / VLA-Corrector / Coda 已占「滚动/修正」叙事，论文必须逐条切割（训练期 vs 推理期、可训练 vs 冻结、状态空间 vs 像素），否则审稿直接判增量不足。
- 若 2.4 的成果只是「小号 REACT」，增量不足——2.5 正则消融是论文立命之本，两块必须一起投。
- E1+E2 的隐含攻击（「一步够了，为什么要闭环多步修正器？」）必须正面回答：回答=恢复能力与欠驱动扰动（他们测 open-loop 成功率、桌面任务；我们测漂移恢复、空中欠驱动）。
- D6 的判据意味着 2.5 存在「正则不赚」的合理区域（大样本+先验偏差大）——预注册要写清该区域的预期，负结果同样记录。
- W7/2.1/2.2/2.2b 四连证伪是新论点论据，不得改写为收益（组规则）。
- 全部摘要级覆盖；π0-FAST 官方条目未检索到、PGDP 缺 arXiv ID，见 §6 待补。

## §6 来源与待补

- 全部 arXiv 链接见 §2 各行；关键 venue 核验：2505.01179=CoRL 2025（爱丁堡研究门户）、2610.12007=CoRL 2026 Spotlight、2610.30735/2609.24155=CoRL 2026（arXiv 注释）。
- **待补**：① π0-FAST 官方 arXiv 条目（标题检索 0 命中，引用走 π0 官方渠道）；② PGDP 的 arXiv 版本 ID（现仅 IEEE DOI 10.1109/11553392）；③ L4DC 2026 接收论文风格样本（若投 L4DC）；④ 精读清单：REACT、VLA-Corrector、AdaWorldPolicy、Kunkel(2610.15689)、APEX、PPO-DAP、Coda、When One Step Is Enough、Diff-DAgger。
- PDF：`pdfs_robot_learning\` 37 篇（含校验，清单以下载日志为准）。
