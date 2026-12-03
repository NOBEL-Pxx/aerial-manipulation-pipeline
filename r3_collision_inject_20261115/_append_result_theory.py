import io, pathlib, datetime

MARK = "<!-- THEORY_REWRITE_20261118 -->"

body = """

## 理论骨架重构：从"三种表示"到"表示 + 值域 arity"（2026-11-18）

""" + MARK + """

### 14.1 为什么改

用户直接追问"理论层面有革命性的突破创新吗"。逐条核对 §II-D 后的结论是**没有**：

- 原 Prop 1（structural silence）的证明是 `$G$ returns $\\phi(\\min_{p\\in\\mathcal{M}_G} d(x,p))$` 的直接展开——集合不含 $o$，最小距离与 $o$ 的内容无关。这是定义的展开，不是定理。
- 原 Prop 2 是"$P$ 只是 $\\mathcal{M}_P$ 的函数"这一前提的函数性推论。
- 原 Prop 3 是 Prop 1 的逆否。
- 原 Corollary"阈值划分 $\\mathcal{M}$ 而不扩大 $\\mathcal{M}$"是集合论常识。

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
| **Prop 1** | structural silence（定义展开） | **fail-open dilemma**：`|V|=2` 且 clear 被消费为许可 → 在 $\\mathcal{U}$ 上必返回 clear；证明走"在 $\\mathcal{U}$ 上无证据却必须二选一；答 blocked 则禁止任何未建图空间内的运动，soundness 与 liveness 不可兼得，故答 clear；这是接口条款不是实现缺陷，只有第三值或随行的覆盖声明能解除它" |
| 原 Prop 1 | 一级命题 | **降为 Corollary 1**（$G$ 二值 → 必 clear，refinement 无用） |
| 新增衔接 | 无 | $P$ 三值且用对了（空图返回 undecidable 而非 clear），但其失败在下一层：gate 把 undecidable 当 unconstraining，等于**在消费者端恢复了二值行为**，`A correct verdict space does not survive a consumer that discards it` |
| **Prop 3** | heterogeneous witness | **删除**（未被正文引用；其内容由 Corollary 1 + Corollary 2 + §V-B 覆盖） |
| 原 Corollary | 阈值划分 $\\mathcal{M}$ | **Corollary 2（the blind interval）**：$\\mathcal{M}_G$ 冻结于 $t_0$，$t_0$ 之后创建且距航段小于阈值的障碍必被当 clear 放行；失败集是时空中的**区域**而非概率，任何阈值都不缩小它 |
| §II-D 收束句 | `...because $\\mathcal{U}$ is non-empty and because two of them were never given the world.` | `...because $\\mathcal{U}$ is non-empty, because two of them were never given the world, and because the one that was given it cannot say so before contact.` |

### 14.3 论证上真正变化的地方

改前：三种判据测三种表示，所以它们各自失败。
改后：**两层失败**。

1. **值域层**（$G$）：二值判据在 $\\mathcal{U}\\neq\\varnothing$ 时**必然** fail-open。这与算法、阈值、分辨率无关，只与值域有关。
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
8. Table II 叙述段压 1 行（`At every setting above` → `Above`，`corollary of Sec.~\ref{sec:formal}` → `Corollary~2`）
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
| `\\ref` → `\\label` | 7 个 label、11 处引用，无缺失、无未引用 |
| `\\cite` → `\\bibitem` | 16 个 key 全部闭合，无孤立 bibitem |
| 命题编号 | Prop 1 → Cor 1 → Prop 2 → Cor 2，连续无断号 |
| 回滚点 | `main.tex.bak_theory_20261118_0010`（35,604 B，改动前） |

### 14.6 没有做的

- **没有把 Table II 十档 sweep 改成"界定边界"式**。它现在仍在测一件 a priori 必然的事（Corollary 2），对工程读者有说服力、对理论审稿人是负资产。改它要重写 §IV-E 的叙事与表头，属下一轮工作量。
- **没有做与 ViSafe / Poisson safety filter / latent-space reachability 的原则对照**。四条 design principles 与这三篇高度重叠，论文引了但未对照，是理论定位上的可见漏洞。
- **没有给"必然失败域"的定量界**（只给了定性刻画：t0 之后 + 距离小于阈值）。要做得引入 map 冻结时刻与探测半径的形式化，篇幅上不现实。
"""

p = pathlib.Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\RESULT.md")
old = p.read_text(encoding="utf-8")
if MARK in old:
    print("skip: marker exists")
else:
    p.write_text(old.rstrip() + "\n" + body, encoding="utf-8")
    print("appended, new size:", p.stat().st_size)
