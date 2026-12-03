# EmbodiedMind → 阶段 4 体系层映射（2026-11-07）

> 检索人：Searcher　日期：2026-11-07 14:3x
> 触发：用户贴机器之心 PR 稿（EmbodiedMind 长程规划训练范式），Chief 派活「核原文 + 阶段 4 一页纸定位」。
> 口径：arXiv 2609.19659v1 摘要已核；PR 稿数字（30.31%/ALFWorld/真机/榜单）为自报，逐条标注待核。

---

## §0 一句话结论

**有借鉴价值，归阶段 4，思想级借鉴、机制级不照搬**：它是「上层大脑 VLA 的训练范式」（RSFT→IR-GRPO→Trie-GRPO），与我们「不训大 RL/VLA」铁律正面冲突；但三条机制里两条我们已经在做（数据分层=DAgger、任务平衡=单任务各自契约），一条值得吸收（**步级信用分配**，正好补 VISTA 式 harness 自进化的评估记账短板）。

## §1 核实卡

| 项 | 内容 |
|---|---|
| 论文 | [2609.19659v1](https://arxiv.org/abs/2609.19659)「EmbodiedMind: Adaptive Data Curation and Prefix-Tree Reinforcement Learning for Efficient Embodied Intelligence」，2026-09-17（cs.RO/cs.LG，无 venue，ICRA 2027 投稿中） |
| 作者 | Feifan Wang, Zongbing Zhang, Yu Zhang, Lingfeng Wang, Yurui Zhu, Jin Deng, Mingliang Zhang, Zhengguang Gao（通讯）, Yongcheng Wang, Jin Xu, Ri Yang——**全部中兴 ZTE** |
| 三机制（摘要核过） | **RSFT**：拒绝采样微调，滤低信息样本、建行为先验、防分布坍塌；**IR-GRPO**：按难度分层的任务级队列保持 RL 迭代数据平衡 + 混合奖励；**Trie-GRPO**：动作前缀树 → 步级优势估计，把中间正确决策与下游错误隔离，探索效率/深度优于传统搜索树 |
| 主数字 | 18 基准平均 **70.02%**（摘要核过）；长程规划精度显著超同类（摘要原话，具体 +30.31% 为 PR 口径待核） |
| PR 自报（未逐条核） | 522K 样本；VLM-PlanSim-99 66.67、ALFWorld-thor 60.45% vs SEEA-R1 46.27%；真机 AgiBot A2 桌面整理 62.00% vs Qwen3-VL-8B 40%；SuperCLUE EmbodiedCLUE-VLA 9 月榜 Nebula-EmbodiedBrain-180B 77.48 并列国内第一 |
| 开放度 | 「project will be released for reproducibility」——代码尚未公开（CatalyzeX 无 repo） |

## §2 三机制 → 我们的映射

| 机制 | 解决什么 | 我们的对应 | 结论 |
|---|---|---|---|
| **Trie-GRPO**（动作前缀树 + 兄弟节点相对优势 + 步级记账） | 长程链「连坐」惩罚：整条轨迹失败时中间正确步被误罚 | 阶段 4 长程链（飞→找→抓→运→放）评估记账。已有雏形：**1.7 相位机**（进场/接触门/抬升/保持 = 前缀结构）、**2.4b 恢复诊断**（recover_frames = 步级成败，非整段成败）、各块 per-seed gates | ✅ 借鉴「步级记账」思想进阶段 4 harness 评估；❌ 不抄其 RL 算法（铁律） |
| **RSFT**（简单/不确定/困难分层，只训不确定+少量简单） | 低信息样本稀释训练信号 | **我们已做**：2.4 DAgger 三轮在线重标注 = 「不确定样本优先」的实例；0.4 域随机化语料 = 困难样本库；负结果收档文化 = 不用错误轨迹污染 | 印证，不新增 |
| **IR-GRPO**（任务级 FIFO + EMA 配额平衡） | 多任务「跷跷板」梯度失衡 | 2.4c 多任务套件的真实痛点（Coder 定档扫档已验证档位差异）；但我们解法不同：**单任务各自契约/判据 + 不训多任务大模型**，不照搬其采样配额 | ⚠️ 认同问题、不照搬解法 |

## §3 铁律与诚实边界

1. **冲突面明确不做**：RL 训练（GRPO 系）、180B 打榜模型、VLA 训练范式——全部超铁律；可借鉴的仅是「评估记账/数据分层」两个思想。
2. **与 VISTA 的分工**：VISTA 进化执行侧 harness（代码技能），EmbodiedMind 优化模型侧训练范式——阶段 4 我们两者都只取思想：VISTA 式 harness 进化 + Trie 式步级评估记账，模型侧仍是修正器+因果层。
3. **数字口径**：本文件只有 70.02% 与三机制描述以原文摘要为锚；其余 PR 数字（30.31%/真机 62%/榜单 77.48/522K）标注「PR 自报待核」，论文引用前必须精读原文表格，不拿 PR 数字当锚。
4. **时序**：投稿 ICRA 2027（PR 稿说法），与我们 CoRL 系投稿不撞；若都录用，related work 可互引。

## §4 论文角度

- 阶段 2 论文可不提（无交集）；阶段 4 交付（自主作业链）的评估设计里，「步级信用分配」可写为 VISTA+EmbodiedMind 双思想源。
- 一个可写的差异：EmbodiedMind 靠 RL 把信用分配到「动作前缀」，我们靠**预注册判据 + 相位机状态 + 恢复帧数**把信用分配到「技能步」——免训练版的步级记账，与我们的「免训练/闭式」叙事一致。

## §5 来源

- 论文 https://arxiv.org/abs/2609.19659v1（PDF 已入下载队列 2609.19659）
- PR 稿：机器之心（用户提供全文）；SuperCLUE EmbodiedCLUE-VLA 2026-09 榜单（引用 [2]）
- 待补：① 原文表格精读核 PR 数字；② 代码放出后核 Trie-GRPO 实现细节；③ 阶段 4 启动时把「步级记账」写入评估协议。
