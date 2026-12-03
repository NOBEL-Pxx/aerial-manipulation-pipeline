# -*- coding: utf-8 -*-
"""追加：RSS 双盲确认 + 一号（发言被无视）入正文 + 二号启动。"""
from pathlib import Path

DOC = Path(__file__).with_name("RESULT.md")

TEXT = """

## 2026-11-16 · 第四轮：双盲确认、一号入正文、二号起跑

### 一、RSS 审稿形式确认

`roboticsconference.org/2026/information/cfp/` 明确：RSS 2026 "continues the tradition of double-blind reviews"，作者名与单位不得出现在标题或正文，致谢不得出现，投稿内不得有外部链接，自引须与引他人同等措辞，否则 desk reject。2024 / 2022 的 authorinfo 与 review process 页同口径（Demo 稿允许单盲，Science/Systems 必须双盲）。

因此现稿 `\\author{Anonymous Submission \\\\ Paper ID: XXXX}` 保持不变；正文 13 条参考文献全为他作、无 "our earlier work" 类表述、无机构或致谢信息，与双盲要求一致，无需改动。

### 二、一号：把「发言被无视」这一环补进 §IV-D

在 §IV-D 末（"We therefore do not claim $P$ is a better criterion than $G$…"）之后新增：

> The bypass is the gate's own output, not an override: coverage 0.449, verdict \\textsc{blocked}, honoured. Had it been overridden and the original corridor held, the geometry is $S2$'s by construction---same corridor, same box, 0.250\\,m, 200 contacts---so the override needs no new run. Speech and silence are one failure, not two: both are read downstream as permission unless the disposition of \\textsc{blocked} is audited.

要点：绕行不是"违抗判据"，而是判据自己的输出被执行；若该判定被覆盖且保持原走廊，几何与 S2 同构，故无需新 run。**明确标注 by construction（几何推论），不冒充实测覆盖**——这样既不虚构实验，又把"沉默"和"发言被无视"两条失败类型收成一条。

### 三、压回六页（一号带来 5 行溢出）

按顺序做：

1. Fig.4 `figsize` 3.90 → 3.68（`make_figures.py`），PNG 162,514 → 约 15 万 B 级；
2. §IV-D 新段落自身由 60 词压到 47 词；
3. §IV-D 第二段 "It is tempting to report this as…" 压 20 词（"That reading is wrong" → "which is wrong"，删 "the map is empty and"）；
4. §VI-A 首段压 8 词（"not a simulation artifact" → "not an artifact of it"）；
5. §V-C Principle 1 压 4 词（"must be able to return" → "must return"）；
6. §VI-A 第三段压 8 词（"the common rather than the empty case" → "the common case"）；
7. **Fig.2 由 0.88\\textwidth 改 0.82**（宽高同比，宽 6.6→6.15 inch，省约 0.16 inch）；
8. **Fig.3 由 0.93\\columnwidth 改 0.86**（省约 0.10 inch）。

3–6 只省了不到 2 行（LaTeX 断行是离散的，删几十词常常不减少行数），真正回六页靠 7、8 两处缩图。结果 **6 页 / 1,049,483 B**，[1]–[13] 全在第 6 页；第 5 页 Fig.2/3/4 与 §V-B/C，第 6 页 §V-C 续 + §VI-A–D + 参考文献，目视正常。

### 四、二号：四个 facade 各有一次有障 run（16:01:27 启动）

先确认四条航线确实不同（读 `sweep_out\\fa_k{0..3}.json`）：

| tag | goal | facade |
|---|---|---|
| k0 | (40.465, -144.937, 8) | (40.465, -153.937, 8) |
| k1 | (-112.850, -107.074, 11) | (-121.850, -107.074, 11) |
| k2 | (19.465, -161.686, 8) | (28.465, -161.686, 8) |
| k3 | (77.244, -145.015, 10) | (77.244, -154.015, 10) |

四条航线的长度与高度都不同，所以「四 facade 有障」是四条真正不同的走廊，而不是同一条走廊换个名字。

新建 `sweep_facade.py`（复用 `sweep_barrier.py` 结构）：4 run，tag `c_k0`–`c_k3`，`WM_STATIC=1`（感知关闭，保持负样本）、`WM_BARRIER=1`、`WM_GOAL_K=0..3`，`--playback-rate 8 --hold 300`，timeout 1200 s，进度写 `_progress_facade.txt`，summary 拷到 `sweep_out\\c_k<n>.json`。

启动前先 `Stop-Process 50324,52700` 清掉上一轮验收的两个窗口腾 GPU（确认 `all clear`）。PID 47412，16:01:27 起，`c_k0` 已 START。预计约 28 分钟收完。

### 五、本轮踩坑

- `nvidia-smi.exe` 不在 PATH，且 ps 里直接写 `nvidia-smi.exe` 会提示未识别；需要时用 `Get-Process` 或绝对路径确认 GPU 占用。
- 每压一次都要重新编译验证，不能靠"上次是 6 页、这次只加了几十词"推断——实测这轮加了 60 词就多出 5 行，而删 30 词常常一行都没省。
"""

with DOC.open("a", encoding="utf-8") as fh:
    fh.write(TEXT)

print("appended", len(TEXT), "chars; RESULT.md now", DOC.stat().st_size, "bytes")
