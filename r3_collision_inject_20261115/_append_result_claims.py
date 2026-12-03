import io
import os

P = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\RESULT.md"
MARKER = "## Abstract 承诺与正文兑现（2026-11-17）"

SEC = MARKER + """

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

7 个 `\\\\label` 全部被引用：`sec:formal` 2 次、`tab:attrib` 1 次、`fig:verdicts` 2 次、`sec:threshold` 1 次、`tab:threshold` 2 次、`sec:twoeng` 1 次、`fig:timeline` 3 次。无死链。

**统一 1 处措辞**

摘要原写 ``state four requirements''，正文 §V-B 标题为 ``Four design principles''、后文又用 ``Principle 2''——同一组东西两个名字，读者会找不到对应的「requirements」。摘要改为 ``state four design principles''，与正文标题逐字一致。

**编译**：6 页，192,720 B。
"""

if os.path.exists(P) and MARKER in io.open(P, encoding="utf-8").read():
    print("already appended, skip")
else:
    with io.open(P, "a", encoding="utf-8") as f:
        f.write("\n\n" + SEC)
    print("appended, size =", os.path.getsize(P))
