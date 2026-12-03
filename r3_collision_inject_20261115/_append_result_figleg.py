import io
import os

P = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\RESULT.md"
MARKER = "## 图表可读性核查与 Fig.2(c) 图例修正（2026-11-17）"

SEC = MARKER + """

**插入参数与实际字号**

两张跨栏图均为 `\\includegraphics[width=\\textwidth]`，源 figsize 宽度 7.16 in = 515.5 pt，IEEEtran conference 的 `\\textwidth` ≈ 516 pt，缩放比约 1.001——设计字号即印刷字号，不存在缩水。

| 元素 | 设计字号 | 印刷字号 |
|---|---|---|
| 面板标题 (a)(b)(c)(d) | 8.6 pt | 8.6 pt |
| 轴标签 x / y | 7.2 pt | 7.2 pt |
| 刻度标签、Fig.2(a) 图例 | 6.8 pt | 6.8 pt |
| Fig.2 内散文式标注 | 6.6 pt | 6.6 pt |

最小值 6.6 pt，两栏印刷下可读，未触碰 6 pt 下限。

**Fig.2(c) 图例压线（已修）**

原设置 `ncol=2`、`fontsize=6.5`。该面板按 `width_ratios=[0.92,0.98,0.80,0.72]` 只占约 1.4 in（≈100 pt）宽，两列 handle + 文本（"blocked" + "undecidable"）合计 ≈ 90 pt，左对齐后右端正好落在轴框上。把 PNG 放大 3 倍逐像素目检确认：**"undecidable" 末字母与右侧 spine 重叠**，印刷后会粘连——不是审美偏好，是缺陷。

修法：`ncol=1` 竖排三行；`handletextpad` 0.18→0.24、`labelspacing` 0.22→0.16 收紧行距；`fontsize` 6.5→6.8 与刻度标签及 Fig.2(a) 图例统一。

复核：图例宽约 54 pt，右端余量约 10% 面板宽；图例下沿落在 coverage ≈ 0.62，最高数据点 0.54，无遮挡。

**数据未变**：重跑后自检仍为 `S2 min clearance = 0.2505 m`、`run10 min clearance = 3.4211 m`。

**编译**：6 页，192,221 B；Type3=0 / TrueType=8 / Type1C=17 未变；P6 目检确认图例竖排、不压线、整图收尾完整。

**产物变化**：`fig4_clearance_timeline.pdf` 44,436 → 44,452 B；`.png` 188,830 → 189,869 B。
"""

if os.path.exists(P) and MARKER in io.open(P, encoding="utf-8").read():
    print("already appended, skip")
else:
    with io.open(P, "a", encoding="utf-8") as f:
        f.write("\n\n" + SEC)
    print("appended, size =", os.path.getsize(P))
