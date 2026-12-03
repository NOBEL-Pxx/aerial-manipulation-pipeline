import io
import os

P = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\RESULT.md"
MARKER = "## 格式合规核查（2026-11-17）"

SEC = MARKER + """

按 RSS CFP 的硬性条款逐条自查，判据取自 PDF 结构与源码双通道。

| 检查项 | 结果 | 依据 |
|---|---|---|
| 页数 | 6 页（上限 6） | `/Type/Page` 计数 |
| 页面尺寸 | 612 × 792 pt = US Letter 8.5×11 in | 解压对象流 `/MediaBox [0 0 612 792]`，无 `/CropBox` |
| 页码 | 无 | P1–P6 逐页目检，页脚全部空白；源码无 `\\\\pagestyle` / `\\\\thispagestyle` 覆盖，沿用 IEEEtran conference 默认 |
| Draft / Preprint / Camera-ready 标记 | 无 | 解压后全对象流逐词搜索，0 命中 |
| 致谢 | 无 | 源码无 `\\\\thanks`、无 `Acknowledg*` |
| 外部链接（YouTube/GitHub/机构页） | 无 | 源码无 `http://` `https://`，无 `github` |
| 脚注 | 无 | 源码无 `\\\\footnote` |
| 行距/字号是否被动 | 未动 | preamble 仅设 `\\\\textfloatsep` `\\\\floatsep` `\\\\intextsep` `\\\\abovecaptionskip` `\\\\belowcaptionskip`（浮动体间距），无 `\\\\linespread` `\\\\baselinestretch` `\\\\fontsize` |
| 文档类 | `[conference]{IEEEtran}` + `\\\\IEEEoverridecommandlockouts` | 与官方模板一致 |
| 作者区 | 双盲，无真名无单位 | 见下 |

**标题区措辞修正**

原为 `\\IEEEauthorblockN{Anonymous Submission}` + `Paper ID: XXXX`，与官方模板示例句不一致。已改为模板原文字面：

```
Author Names Omitted for Anonymous Review
Paper-ID: XXXX
RSS 2027 Stage 1 -- Extended Abstract
```

`Paper-ID` 由 `Paper ID` 改为模板写法（连字符 + 冒号），ID 仍为占位 `XXXX`，待 OpenReview 分配后替换（OpenReview 投稿完成后才下发 ID）。第三行为本稿自加的 Stage 说明，不改变模板结构。

改后重编译：6 页，192,247 B；P1 目检确认新句单行居中、未换行、Abstract 起始位置未移动。

**字体族说明（沿用前轮决定，不翻案）**

`\\\\usepackage{newtxtext}` 使正文衬线族为 TeX Gyre Termes X（Times 度量），数学仍为 Computer Modern，与 RSS 已录用论文的实测构成（正文 NimbusRomNo9L/Times-Roman、数学 CM）一致。RSS 的硬约束是「PDF 只允许 Type-1 字体」，本稿 Type3=0、正文与数学全部 Type1C，满足；若改回 Computer Modern 反而与同会场论文的字体构成不同。
"""

if os.path.exists(P) and MARKER in io.open(P, encoding="utf-8").read():
    print("already appended, skip")
else:
    with io.open(P, "a", encoding="utf-8") as f:
        f.write("\n\n" + SEC)
    print("appended, size =", os.path.getsize(P))
