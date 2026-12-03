import io

P = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\RESULT.md"
MARKER = "## 模板字体合规修正：Latin Modern → Times（2026-11-17）"

SECTION = """
## 模板字体合规修正：Latin Modern → Times（2026-11-17）

**触发**：投稿前自查清字体警告时发现，`main.pdf` 正文渲染为 `LMRoman*`（Latin Modern），而非 IEEEtran/RSS 模板应有的 Times。

**判据（用 RSS 自己的论文）**：扫本地 `RSS_papers` 8 篇已录用论文的内嵌字体名，5 篇有字体数据者正文衬线字体全部为 `NimbusRomNo9L-Regu` / `Times-Roman`（URW Times 克隆），数学为 `CMMI/CMSY/CMEX/CMR` 系：

| 论文 | 正文字体 | TrueType(/FontFile2) | Type3 |
|---|---|---|---|
| RSS2024_109 MPCC | NimbusRomNo9L + Times-Roman | 2 | 0 |
| RSS2024_15 RialTo | NimbusRomNo9L | 27 | 0 |
| RSS2024_38 CAPT | NimbusRomNo9L + Times-Roman | 0 | 0 |
| RSS2025_01 PFD | NimbusRomNo9L + TimesNewRomanPS | 26 | 0 |
| RSS2025_07 certifiable mapping | NimbusRomNo9L + MyriadPro | 0 | 0 |

（RSS2025_02 / _113 / _116 三篇未扫到 BaseFont，不计入）

**两条结论**：
1. 正文必须是 Times 系 → 我们的 Latin Modern 属模板字体偏离，已修。
2. 图内 TrueType 嵌入（`/FontFile2`）在 RSS 已发表论文中普遍存在（PFD 26 处、RialTo 27 处，PFD 同样含 Arial/DejaVu 字体名）→ RSS CFP 的「only Type-1 fonts」在实际执行上不约束 matplotlib 图，我们图内 8 处 TrueType 不构成 desk rejection 风险，风险关闭，不做图内文字转路径。

**修正过程**：
- `\\usepackage{times}`：无效。tectonic 走 XeTeX，`times.sty` 的 PostScript 名 `ptm` 在 XeTeX 下解析不到，PDF 仍是 `LMRoman*`。
- 改 `\\usepackage{newtxtext}`：生效。正文变为 `TeXGyreTermesX-Regular/Bold/Italic/BoldItalic`（基于 URW Nimbus Roman 的 Times 度量），数学保留 CM——与 RSS 论文的「Times 正文 + CM 数学」组合一致。

**验证**：
- 页数仍 6 页；`main.pdf` 192,199 B（修正前 198,407 B）
- 内嵌字体：正文/数学全部 `/FontFile3`（Type1C）；`/Subtype/Type3` = 0
- 图内 `/FontFile2` = 8（Arial 三名 + DejaVu 两名及其复用），同上表属正常范围
- 逐页目检 P1–P6：双栏流动、Table I/II、Fig.1 三面板、Fig.2 四面板（含 (c) 图例两行未溢出）、refs [1]–[16] 收尾全部正常
- 编译警告两条，均无害且已目检：`main.tex:140 -> cmr6`（Table I 内小字号数学回退）、`main.tex:286` features 请求（`\\textsc{undecidable}` / `\\textsc{clear}` 小型大写，渲染正常）

**备份**：`main.tex.bak_font_20261117_004154`（33,977 B，修正前快照）

**附带效果**：Times 比 Latin Modern 窄，第 6 页出现约 0.2 页富余。RSS 明确「page limit 是 ceiling not floor，reviewer 偏好不冗长」，不强行填充；富余留给后续补实验细节。

**仍未动**：`Paper ID: \\texttt{XXXX}` 占位符待 OpenReview 分配后替换；图内 Arial/DejaVu 混排（Arial 缺希腊/数学字形时回退 DejaVu）保留，与 RSS 已发表论文的同类现象一致。
"""

text = io.open(P, encoding="utf-8").read()
if MARKER in text:
    print("already present, skip")
else:
    with io.open(P, "a", encoding="utf-8") as f:
        f.write(SECTION)
    print("appended", len(SECTION.encode("utf-8")), "bytes")
print("size now", len(io.open(P, encoding="utf-8").read().encode("utf-8")))
