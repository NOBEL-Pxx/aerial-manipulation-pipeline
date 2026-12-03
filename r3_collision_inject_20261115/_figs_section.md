
---

## 插图重做轮（2026-11-16，RSS 2027 Stage 1）

判据：按顶会印刷硬标准执行——最小字号 ≥6 pt（按最终版面尺寸换算，不按画布英寸）、
线宽 ≥0.6 pt、`pdf.fonttype` 与 `ps.fonttype` 均为 42、无 Type-3 字体、纯白底、
面板互不遮挡、无 UI 残留、矢量 PDF 入稿。

### 重做的三张图

**Fig. 1 `fig2_three_verdicts`** —— 弃用原“灰底圆角卡片 + 表格行”结构（那更像 PPT），
改为双栏 teaser 三列并置，7.05 × 2.42 in。每列 = 判据符号 + 名称 + 迷你面板 + 读数 +
verdict + 斜体注脚，底部一行结论。三块面板全部来自真实数据：P = 9×6 空体素栅格
（`occupied_voxels.json` 字面为空）；G = 0.25 m 红虚线到 9.010 m 绿实线的距离尺
（barrier 不在资产内）；C = 202 接触帧的力曲线（`contact_probe.json`，峰值 133.7 N）。
字号 6.2–13 pt。

**Fig. 2 `fig4_clearance_timeline`** —— 由竖排三行 3.4 in 改为双栏三格横排 7.05 × 2.10 in，
`add_gridspec(1, 3, wspace=0.62, width_ratios=[1.05, 1.10, 0.78])`。(a) 全段净空（对数）
+ 1.0 m 阈值灰带 + 两架次极小值标注；(b) 撞击窗口，左轴净空、右轴接触力，202 帧接触
区间打红底；(c) 单段内 7 次 gate 决策的覆盖度与 verdict 三色编码。

**Fig. 3 `fig3_trajectories`（本轮移出正文，文件保留）** —— 已按新规格重绘（3.08 × 3.34 in，
视窗收到撞击区 20 m，图例移出轴外两行），但 6 页版面容纳不下第三张图，故不入稿；
其几何信息与体素计数（164 occupied / 1,330 free）已并入 §V-A 正文。

### 移出正文的两张

- **双窗截图 `fig1_dual_impact.png`**：原图带 Unity 窗口标题栏 `r3_unity_frontend_v2`、
  两个中文 ImGui 面板、Isaac 菜单栏与 `Campus Flight Controls` 浮窗，属工程痕迹；
  且缩到能进 6 页的尺寸后 HUD 字号只剩 3–5 pt，等于无图。§IV-G 保留全部数值
  （seq 624 / frame 2356 / state age 1 ms / 0 mapped cells / 机体位姿），仅去掉配图。
- **`fig3_trajectories`**：见上。

### 版面结果

`main.pdf` **6 页 / 147,644 B**，Refs [1]–[13] 全在第 6 页。Fig. 1 与 Fig. 2 均为
`figure*` 跨双栏、`width=\textwidth`，在 PDF 中均为矢量。删图腾出的空间同时把 §V-A
的几何描述补全，未再删正文。

### 字体核验

`_check_fonts.py` 解压 PDF 对象流后检查：三张图 PDF 均为 `/Type0` + `/CIDFontType2`，
`main.pdf` 为 `/Type0` + `/CIDFontType2` + `/Type1`，四份文件均无 `/Type3`。
