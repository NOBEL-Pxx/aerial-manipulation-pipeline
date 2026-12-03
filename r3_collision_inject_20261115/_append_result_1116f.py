# -*- coding: utf-8 -*-
"""追加：四走廊 × 感知开启（s_k0..s_k3）。"""
from pathlib import Path

DOC = Path(__file__).with_name("RESULT.md")

TEXT = """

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

> With perception on, the same four corridors all avoid it (2.3--4.6\\,m, zero contacts); on two, the gate never returned \\textsc{blocked}---avoidance came from \\textsc{undecidable} forcing a stop, not a named hazard.

### 五、压回六页（新增约 30 词）

第一次编译溢出到第 7 页（[11]–[13] 单独成页）。两轮压缩：

1. §VI-D Outlook 首段 50 → 40 词，收尾警句 45 → 33 词；
2. §VI-C Internal 删「A single seed is used」，16 → 9 词；
3. §VI-C External 删「We do not claim the effect generalises to every asset–sensor pairing」，18 → 3 词（**注**：这一处第一次 Edit 误删了 `\\emph{External.}` 段落标记并把首词拼成 "Invarance"，已立即在同一轮修回）；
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
"""

with DOC.open("a", encoding="utf-8") as fh:
    fh.write(TEXT)

print("appended", len(TEXT), "chars; RESULT.md now", DOC.stat().st_size, "bytes")
