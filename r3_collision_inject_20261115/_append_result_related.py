# -*- coding: utf-8 -*-
import io, os

P = os.path.join(os.path.dirname(os.path.abspath(__file__)), "RESULT.md")

TEXT = """

## Related Work 补三篇 RSS 近作与 6 页收口（2026-11-17）

### 三篇文献的事实口径

三篇均取自 RSS 官方论文集，PDF 已下载在 `C:\\Users\\Administrator\\Doubao\\chats\\2026-10-30\\new-chat\\RSS_papers\\`，逐篇读首页核准。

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
| 3 | Intro 四段 + §II 判据三小节 + §IV/§V 多段 + 贡献列表 + 两表 `\\arraystretch` | 4 条 `[13]`–`[16]` |
| 4 | Fig.1 图高 2.42→2.28、Fig.2 图高 2.18→2.06 | 3 条 `[14]`–`[16]` |
| 5 | `\\floatsep`/`\\intextsep` 7pt→5pt、`\\abovecaptionskip` 3pt→2pt、bibliography/itemize `\\itemsep`、Abstract 微缩 | 2 条 `[15]`–`[16]` |
| 6 | Fig.1 →2.16、Fig.2 →1.94、Outlook 两段合并 | 1 条 `[16]` |
| 7 | `\\arraystretch` 0.92→0.88、Fig.1 →2.10、Fig.2 →1.86 | **0 条，收进 6 页** |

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

### 仍未做的

- `REAL_ROBOT_QUESTIONS.md` 未按 `venue_gap.md` 实际答复逐条回填。
- 真机答复标注为「还没完成、不是最终版本」，§VI-A 仍写「would add」而非「required」，待对接方给出确定版本后再定。
- `figs_rss.py` 中 `inset_approach()` 已无调用但未删除（残留）。
- `threshold_sensitivity.json` 里 f2205 的 0.2817 未回改标注为「指令值」，脚本输出未回改。
"""

with io.open(P, "a", encoding="utf-8") as f:
    f.write(TEXT)

print("appended, new size =", os.path.getsize(P))
