# -*- coding: utf-8 -*-
"""Append the CFP verification note to RESULT.md (idempotent)."""
from pathlib import Path
import sys

P = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\RESULT.md")
MARKER = "<!-- CFP_CHECK_20261117_2355 -->"

BODY = MARKER + """

## 十三、RSS 规则核查（2026-11-17）

### 13.1 取到的官方原文

`https://roboticsconference.org/2026/information/cfp/` 全文已抓取（3,162 tokens）。要点：

| 项 | 官方原文 |
|---|---|
| 页数 | "RSS 2026 has a maximum paper length of **8 pages, excluding references**" |
| 模板 | IEEEtran，`https://roboticsconference.org` 提供 LaTeX/Word 两版 |
| 格式禁令 | "Do not modify the formatting provided in the templates... may result in a Desk Rejection"；"do not include any additional markings such as *'Draft'* or *'To appear in …'*"；"does not contain page numbers" |
| 字体 | "must only contain Type-1 fonts (and Embedded True Type fonts if prepared under Word)" |
| 双盲 | ①作者名/单位不出现在标题或正文（References 除外）②无致谢 ③无外链 ④metadata 匿名 |
| Paper ID | "After clicking the Submit link, your paper submission will be assigned an ID... enter this ID at the end of your title as instructed in the paper template" |
| 提交系统 | OpenReview，首次作者需账号；无机构邮箱的账号审核可达两周 |

### 13.2 RSS 2027

`https://roboticsconference.org/2027/information/cfp/` → **link dead**（2026-11-17 实测）。RSS 2027 的 CFP 尚未发布，**"Stage 1 = 6 页 extended abstract" 无官方原文佐证**，来自本任务既定口径。

### 13.3 对当前稿的判定

| 项 | 现状 | 判定 |
|---|---|---|
| 页数 | 6 页（含 references） | 对 RSS 2026 的 8 页不含 refs 口径：远未顶格，合规；对"Stage 1 6 页"口径：恰好，合规 |
| 字体 | Type3 = 0（TT 6 + T1C 17） | 合规 |
| 页码 | 无 | 合规 |
| Draft 标记 | 无 | 合规 |
| 双盲 | 作者名省略、无致谢、无外链、metadata 匿名 | 合规 |
| Paper-ID | `\texttt{XXXX}` 占位 | **正确做法**：官方要求提交后填，现无从填写，占位即为模板规定状态 |

### 13.4 已记录的风险

标题区第二行为自加的 `RSS 2027 Stage 1 -- Extended Abstract`。官方模板无此行，"additional markings" 的灰区：若 2027 CFP 要求标注投稿轮次则必需，若不要求则可能被视为额外标注。因 2027 CFP 不可得，暂保留，待 CFP 发布后复核。
"""

text = P.read_text(encoding="utf-8")
if MARKER in text:
    print("already appended, skip")
    sys.exit(0)
with P.open("a", encoding="utf-8", newline="\n") as f:
    f.write(BODY)
print("appended, new size =", P.stat().st_size)
