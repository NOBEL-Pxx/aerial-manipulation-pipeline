# -*- coding: utf-8 -*-
"""追加：四 facade 有障扫描结果 + 正文接入 + 版面收口。"""
from pathlib import Path

DOC = Path(__file__).with_name("RESULT.md")

TEXT = """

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
   > The corridor does not matter either. The same box on four facades---routes of 151 to 164\\,m, altitudes 8, 11, 8 and 10\\,m---gives 0.2499, 0.2499, 0.2500 and 0.2502\\,m, with 200 contacts in all four: a 0.3\\,mm spread across scenarios that share no trajectory.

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
"""

with DOC.open("a", encoding="utf-8") as fh:
    fh.write(TEXT)

print("appended", len(TEXT), "chars; RESULT.md now", DOC.stat().st_size, "bytes")
