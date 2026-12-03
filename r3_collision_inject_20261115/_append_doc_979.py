import pathlib

DOC = pathlib.Path(r"C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat\Unity授权与双窗验收_2026-11-13.md")
block = """
### 9.79 补 run 收口与本轮定稿（2026-11-18）

<!-- DOC_GATE38_20261118 -->

`gates` 一栏的数字口径在本轮全部收敛到 **38 条判决**，这是把第二批 facade 感知跑批（k4–k7）跑完之后、按 run 批次去重得到的结果。

**跑批结果**：`sweep_facade_sense2.py` 的 4 个 run 全部结束，进度文件终态 `ALL DONE`。`s_k4` 在 Isaac Sim 启动期 OOM 崩掉（rc=3221226505，日志 `LLVM ERROR: out of memory`，位置 `_wait_for_viewport` / `teleop_m1.py:295`），没有产出任何判决；当时机器上并存 5 个 python 进程约 19 GB，63.7 GB 内存只剩 21 GB。`s_k5`、`s_k6`、`s_k7` 各成功产出 5 条判决。但 `s_k7` 与 `s_k6` 目标是同一面（goal 都是 `[40.47,-178.44,8.0]`，occ=300、free=1686、events=14，5 条 gate 的 coverage/gate/segment 逐一相同），因此整批剔除。

**判决池**：43 条原始 → 38 条去重后（16 clear / 3 blocked / 19 undecidable）。逐面为 k0 的 3/1/3、k1 的 3/0/4、k2 的 5/1/5、k3 的 1/0/2、k5 的 2/0/3、k6 的 2/1/2。

**阈值分界**：`coverage < 0.40` 的 **19 条全部是 undecidable**，`>= 0.40` 的 **19 条全部是确定判决**（16 clear + 3 blocked），两侧都是零例外，且这次是对称的 19 比 19。新增的 10 条判决没有一条破坏分界。

**绘图**：`figs_rss.py` 的判决池循环改为 `range(1, 8)`，去重只做**批次级**（按 goal 与整批判决序列的指纹）。没有逐条去重是有原因的——`s_k5` 内部就有两条 `(0.3974, undecidable, 473)`，它们是同一次飞行里两次独立的 gate 事件，不是重复记录；逐条去重会把总数误压到 33 并把 19/19 变成 15/18。新版图 168,141 B。

**版面**：Fig.3 之前落在 P7 顶部、正文引用在 P6。压缩 §V-B 与 §VI-A 两段没有用，把 `figure*[t]` 块从 §V-B 引用处前移到 §IV-G 末尾（`\\section{Why the Criteria Fail Together}` 之前）才生效——图落 P6 顶部，与 "Fig. 3 plots the consequence..." 同页。跨栏浮动体的落页由源文件位置决定，不在引用位置。

**口径五处同步**：caption (c) 改 19/19/16/3；§V-A 三句改 19/19/16/3；同句 `seven sensing runs` 改 `six sensing runs`（k4 崩溃、k7 重复，可用独特 run 只有 6 个）；§V-B 改 `nineteen of the thirty-eight`；§VI-B 2) 改 `16 CLEAR, 3 BLOCKED and 19 UNDECIDABLE over 38 gate decisions`（逐面补 k5 的 `2/0/3` 与 k6 的 `2/1/2`），并把 `four corridors` 与标题 `Four corridors, one box.` 一并改 six。

**复核**：`_count_pages.py` 报 7 页，`_audit_refs.py` 报 bibitem 与 label 全闭合、numbered blocks 空，`_check_submission.py` 只剩 `http://www.ams.org`（amsmath 字体内嵌 URL）与 tabular `@{}` 两条固有提示。

最终 **7 页 / 547,011 B**。
"""

DOC.write_text(DOC.read_text(encoding="utf-8").rstrip() + "\n" + block, encoding="utf-8")
print("doc new size:", DOC.stat().st_size)
