# 2.3 Related Work 素材包（可直进草稿，2026-11-07）

> 检索人：Searcher　日期：2026-11-07 19:3x
> 用途：供 Filer 起草 2.3 全文的 Related Work 章节。来源 = 已交付的九份映射文档（OSWAM 基线 / robot learning / benchmark 定位 / Cosmos-MoWorld / VISTA / EmbodiedMind / EgoWAM / 视频综述 / 三篇结构化解耦），口径全部核过。
> 用法：§3 两列表格可直接转成正文对比段；§4 英文句可直接粘贴或改写；§5 引用编号按节顺序排好，Filer 只需替换编号。

---

## §1 建议的 Related Work 结构（6 小节）

1. **Aerial manipulation and pixel-level VLAs**（领域站位 + 竞品）
2. **One-step and few-step action generation**（我们的改向依据 + 与 OSWAM 同源切割）
3. **Closed-loop execution and recovery**（2.4b 的直接技术谱系）
4. **Action priors and regularization**（2.5 的机制谱系与理论锚）
5. **Causal world-action models and benchmarks**（因果 WAM + 基准生态 + 我们的空位）
6. **Future work: harness self-improvement**（一句带过 VISTA/EmbodiedMind）

每节 lead 建议：先一句「该线做什么」，再一句「与我们的差异」，最后一句引用我们的证据（2.4b/2.4c/2.5/四连证伪）。

## §2 两列表格（他们做什么 / 我们差异）

### 2.1 Aerial manipulation & pixel VLAs

| 他们做什么 | 我们差异 |
|---|---|
| AIR-VLA：首个空中机械臂 VLA 基准（物理仿真 + 3000 遥操作演示，四类能力套件） | 我们不训像素 VLA（铁律）；我们做状态空间动力学评估，与其互补而非竞争；不称「首个空中机械臂 benchmark」 |
| AIR-VLA+：级联双解码器（臂→stop-grad→无人机）+ 特征级非对称 MoE（接近/抓取/移动三专家）+ 硬拼接动作空间；48.0 总分、+80.2% vs 单头 π0.5 | 同硬件不同层：他们解「表示耦合」（像素 VLA 大模型），我们解「动力学闭环」（28 通道状态 + 2.4k 参数修正器）；我们引其相位解耦思想但用闭式因果层替代大模型 |
| π But Make It Fly：π0 迁移空中，报告动力学差（dynamics gap），采样期 payload-aware guidance 把抓取 23%→50% | 我们证明同一定位的「推理期物理注入」在修正器层面也有价值（2.4b 60Hz 重规划解锁），但我们诚实报告先验正则增益有限（2.5 四维 1 正 3 负） |
| FlyingToolbox（Nature）：竖叠双机换工具，气流扰动估计+臂补偿，0.80cm 对接（无臂补偿 6–8cm） | 「臂补偿解锁精度」= 我们「修正器补偿解锁健康量级」的外部类比；但我们只做仿真、不承诺真机 |
| D-VLC：去中心化 VLM + 能力感知拆解 + 无学习底层专家 | 阶段 4（自主作业链）参考，不属于 2.3 主线 |

### 2.2 One-step / few-step action generation

| 他们做什么 | 我们差异 |
|---|---|
| OSWAM：imagination tokens 结构化先验 + σ_r 重加噪 → 一步去噪（Eq.5/6）；5B 骨干、40ms RTX5090 | 我们复现其配方机制（控制域最小实现），但先验换成闭式因果 E=Q̃·V；2.1/2.2/2.2b 四连证伪表明该配方在本域不成立——负结果如实记录，不改写为收益 |
| Let It Be Simple：时间步分布偏噪声端即可一步；理论 R_v(t,c) | 一步可行性已由他们证明，我们的贡献不在步数，在闭环恢复与条件化 |
| When One Step Is Enough（CoRL'26）：六个 VLA 实证一步≈多步 | 我们引它作前提，论文主张 =「一步修正器 + 闭环训练 + 60Hz 重规划 → 健康量级」，不主张一步创新 |
| Flow2One / MP1 / HCP / Consistency Policy / Coda / Fast OT couplings：蒸馏、少步耦合、端点修正 | Coda 的「只看修正器」与我们同哲学，但它不做闭环恢复；我们的修正器在闭环数据上重训且有恢复指标 |
| UniWAM / SlotFlow：历史动作先验初始化流匹配 | 先验初始化线拥挤，我们已在其上做了四次证伪，转向「先验作正则」——这是本节的定位核心 |

### 2.3 Closed-loop execution & recovery

| 他们做什么 | 我们差异 |
|---|---|
| REACT（CoRL'26 Spotlight）：滚动去噪 + 错峰流时间步 + 双解耦，推理期精炼冻结模型 | 我们做训练期闭环：修正器在 DAgger 闭环语料上重训；执行体制（10Hz/60Hz）被我们识别为绑定约束 |
| VLA-Corrector：检测-修正（截断 stale chunk + 在线梯度引导），冻结骨干 | 名称近撞；我们修正器可训练、状态空间监控（ρ 只读）顶替其视觉监控 |
| CA³C / DVAC / BID / EAPN / ReEnvision：重规划时机/自适应 chunk/双向解码/噪声对齐/选择性修复 | 同族推理期机制；我们补训练期维度，且以「漂移恢复帧数」为一等指标（他们不报恢复） |
| Diff-DAgger / DMD / DRIFT-DAgger / Policy-Calibrated DAgger：闭环数据聚合/合成 OOD/滑轨训练 | 我们的 DAgger 三轮收敛到专家（RMSE 0.0045、相关 0.976），但 10Hz 体制仍是天花板——这一「学习成功、体制失败」的分诊他们没做过；0.4 域随机化语料可直接对照 DMD |

### 2.4 Action priors & regularization

| 他们做什么 | 我们差异 |
|---|---|
| APEX（衰减先验）/ PPO-DAP（低权模仿损失+KL）/ SPiRL、Behavior Priors（行为先验）/ Learning Action Priors、NAVA-WAM（流匹配动作先验预训练） | 全部是学习式先验；我们的因果先验是闭式 0 参数；2.5 采用「推理期条件化 z=(1−λ)ā」，非训练损失——机制与它们不同，必须写清 |
| Kunkel et al.：显式惩罚何时改进流匹配（方差降 > 偏差²增；依赖样本量/先验权重） | 我们用它作 2.5 消融的理论锚；四维结果 1 正 3 负与判据一致：大样本+先验偏差大区域正则不赚 |
| PhysDiff / PGDP / SGFM / VGB-DM / PG-CFM：物理先验注入生成式的三条机制（投影/源分布/损失正则） | 我们在机制谱系里定位为「推理期条件化 + 闭式先验」，与三条都不同；EgoWAM 是「训练期世界辅助损失」，我们明确区分 |
| CAG-WAM / FACT：学习式因果（SCM/失败因果）进 WAM | 我们闭式因果图（(V,U) 算子、结构手术 8/8、反事实 0.998），不作学习式 SCM |

### 2.5 Benchmarks & evaluation

| 他们做什么 | 我们差异 |
|---|---|
| RoboTwin 2.0 / LIBERO 家族 / ManiSkill3：任务套件 + 扰动轴（RoboTwin-Phys 物理条件、LIBERO-Dynamic 运动+延迟、LIBERO-Pro2.0 鲁棒性） | 都是像素口径；我们补「状态空间 + 空中欠驱动 + 动力学恢复」空位；套件结构仿 RoboTwin 2.0 双档（clean/randomized） |
| AIR-VLA：空中机械臂像素基准 | 与它互补：它测语义/长程，我们测动力学闭环与恢复 |
| 视频世界模型综述：预测空间 × 交互接口 → 六类；「时间连贯≠世界一致性」「频繁重规划可能补偿预测器缺陷」 | 我们是「显式状态 × 交互」第七格；综述 §7.3 原话=2.4b 机制链的引用锚；§7.4 评估清单我们已预注册 |
| Aerial Gym：状态空间无人机仿真平台（无机械臂/无基准） | 工程先例引用；我们的套件在其之上加任务与判据 |

## §3 可直接粘贴的英文段落（带 [n] 引用位）

**2.1**
"Pixel-level vision-language-action policies have recently been extended to aerial manipulation. AIR-VLA [1] establishes the first standardized benchmark for aerial manipulation, comprising a physics-based simulator and 3,000 teleoperated demonstrations. AIR-VLA+ [2] identifies representation coupling between platform-level movement and arm-level manipulation as the main failure mode and decouples them with cascaded dual-action decoders and an asymmetric feature-level mixture of experts over three task phases. For policy transfer, π But Make It Fly [3] reports a dynamics gap between quasi-static fixed-base arms and underactuated flight and mitigates it with payload-aware guidance during sampling. In multi-robot settings, D-VLC [4] combines decentralized VLM reasoning with learning-free motion experts, and FlyingToolbox [5] achieves vertically stacked dual-drone tool exchange under 13.18 m/s downwash with 0.80 cm docking error. Unlike these systems, we do not train a pixel-space policy; our causal layer consumes a 28-channel state representation, and a 2.4k-parameter flow-matching corrector operates at millisecond latency in closed loop."

**2.2**
"Few-step and one-step action generation has been approached through distillation [6], conditional optimal-transport couplings [7], endpoint correction [8], and structured initialization [9,10,11]. OSWAM [9] is the closest in mechanism: it initializes action denoising from learned imagination tokens and renoises them to an intermediate timestep, enabling single-step generation. Concurrent evidence indicates that one-step generation is broadly viable for VLA policies [12,13], with multi-step integration conferring little consistent advantage at scale. Our contribution is orthogonal: we adopt the one-step corrector as the primary object and report a sequence of negative results showing that initializing from a closed-form causal prior is not beneficial in our control regime [our 2.1/2.2/2.2b], which motivated the corrector-first formulation."

**2.3**
"Closed-loop behavior in generative policies is typically handled at inference time, e.g., by rolling denoising over a persistent buffer [14], detect-and-correct truncation [15], adaptive commitment from imagined futures [16] or denoising variance [17], bidirectional decoding [18], and execution-aligned noise [19]. On the training side, DAgger [20] remains the canonical remedy for covariate shift, with diffusion-specific variants that estimate uncertainty [21], synthesize out-of-distribution states [22], slide between offline and online phases [23], and calibrate noise offline [24]. Our work closes the loop during training: the corrector is re-trained on closed-loop DAgger corpora, and we show that the execution regime (10 Hz replanning) rather than the learner is the binding constraint; 60 Hz replanning recovers healthy-policy-level tracking (RMS 0.00164 rad, 2.3× the 60 Hz healthy policy) with drift recovery in 6–7 frames."

**2.4**
"Action priors have been injected as exploration priors [25], skill priors [26], behavior priors [27], decaying regularization [28], low-weight imitation losses and KL anchors [29], and pretrained flow-matching action modules [30,31]. Physics-informed generative policies inject structural knowledge by projecting samples [32], modifying the source distribution [33], parameterizing latent physics [34], or penalizing residual violations [35]. Kunkel et al. [36] analyze when explicit penalties improve flow matching and show that penalization helps exactly when the variance reduction outweighs the squared-bias increase, with the trade-off depending on sample size, model class, noise schedule, and penalty weight. EgoWAM [37] finds that world-prediction targets used as training-time auxiliary losses—semantic DINO features and camera-stabilized 3D flow—transfer better than pixel reconstruction. Distinct from both lines, we use a closed-form causal prior (E=Q̃·V, zero learned parameters) as an inference-time structured condition, and we report the ablation honestly: only the interpretability dimension (near-diagonal Jacobian consistency) improves, while accuracy, robustness, and data-efficiency gains are not supported."

**2.5**
"Benchmarking for manipulation has progressed from task suites [38,39,40] to perturbation axes, including physical-condition diversity [41], motion and inference latency [42], and robustness shifts [43]. A recent survey [44] frames world models by prediction space and interaction interface, emphasizing that explicit-state interactive models remain under-explored. No existing suite targets state-space dynamics recovery for an underactuated aerial manipulator under wind, payload, and actuator degradation; our suite is the state-space counterpart, evaluated with recovery frames, latency budgets, and a frozen grasp row."

**2.6**
"Self-improving harnesses [45] and prefix-tree credit assignment [46] are complementary to our low-level dynamics layer and are left to future work."

## §4 引用编号建议（[1]–[46]）

| 编号 | 论文 | ID |
|---|---|---|
| 1 | AIR-VLA | 2601.21602 |
| 2 | AIR-VLA+ | 2606.12859 |
| 3 | π But Make It Fly | 2603.25038 |
| 4 | D-VLC | 2607.29009 |
| 5 | FlyingToolbox | Nature s41586-025-09575-x |
| 6 | Consistency Policy | 2405.07503 |
| 7 | Fast OT couplings | 2505.01179 |
| 8 | Coda | 2609.21216 |
| 9 | OSWAM | 2610.35850 |
| 10 | UniWAM | 2610.02054 |
| 11 | SlotFlow | 2609.24155 |
| 12 | Let It Be Simple | 2606.05737 |
| 13 | When One Step Is Enough | 2610.30735 |
| 14 | REACT | 2610.12007 |
| 15 | VLA-Corrector | 2607.01804 |
| 16 | CA³C | 2610.07949 |
| 17 | DVAC | 2606.03847 |
| 18 | BID | 2408.17355 |
| 19 | EAPN | 2610.06090 |
| 20 | DAgger | 1011.0686 |
| 21 | Diff-DAgger | 2410.14868 |
| 22 | DMD | 2402.17768 |
| 23 | DRIFT-DAgger | 2502.03822 |
| 24 | Policy-Calibrated DAgger | 2609.30462 |
| 25 | Action Priors | 2101.04178 |
| 26 | SPiRL | 2010.11944 |
| 27 | Behavior Priors | 2010.14274 |
| 28 | APEX | 2505.10022 |
| 29 | PPO-DAP | 2409.01427 |
| 30 | Learning Action Priors | 2606.26095 |
| 31 | NAVA-WAM | 2610.03391 |
| 32 | PhysDiff | 2212.02500 |
| 33 | SGFM | 2508.14807 |
| 34 | VGB-DM | 2602.17477 |
| 35 | PG-CFM | 2609.15536 |
| 36 | Kunkel et al.（penalties in FM） | 2610.15689 |
| 37 | EgoWAM | 2607.08436 |
| 38 | LIBERO | 2306.03310 |
| 39 | RoboTwin 2.0 | 2506.18088 |
| 40 | ManiSkill3 | 2410.00425 |
| 41 | RoboTwin-Phys | 2609.26292 |
| 42 | LIBERO-Dynamic | 2610.24579 |
| 43 | LIBERO-Pro2.0 | 2610.24587 |
| 44 | Video world model survey | 2610.31668 |
| 45 | VISTA | 2610.35051 |
| 46 | EmbodiedMind | 2609.19659 |

备用（正文需要时再加）：π0 2410.24164、Diffusion Policy 2303.04137、ActionFlow 2409.04576、Flow2One 2603.09415、MP1 2507.10543、HCP 2510.26670、AdaWorldPolicy 2602.20057、ReEnvision 2610.17977、OpenSPM 2606.29936、CAG-WAM 2610.14720、FACT 2608.10232、A² 2503.09423、Cosmos 2511.00062、MoWorld 2607.06216、Aerial Gym 2503.01471、CALVIN 2112.03227、SimplerEnv 2405.05916、SDEdit 2108.01073、FM 2210.02747、Rectified Flow 2209.03003。

## §5 投稿方向意见

同意 Chief：**CoRL 主投**。理由：① 该领域 2025–2026 的闭环流匹配/少步生成主战场全在 CoRL（REACT Spotlight、When One Step Is Enough、SlotFlow、Fast OT couplings）；② 我们的卖点是「benchmark + 诚实负结果 + 状态空间 vs 像素」，正是 CoRL 的品味；③ 综述/生态把 RoboTwin 当报数标准，我们的套件结构对齐它。备选：ICLR（若把 Kunkel 判据做成理论小节可加分）、ICRA（系统性强但缺 theory 会被挑）。
