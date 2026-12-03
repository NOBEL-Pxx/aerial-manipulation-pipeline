from pathlib import Path

P = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\RESULT.md")
MARKER = "<!-- FIG1B_TRUNC_20261117 -->"

BODY = """
### 14.21 Fig.1(b) 的 box 截断标记

上一轮留下的最后一处版式硬伤：Fig.1(b) 里粉色 box 块从左边框和底边框溢出，读起来像绘图事故而不是放大。

**根因**不是线宽或 zorder，而是几何本身。`Rectangle` 从 `(CENTER-HALF) = (5.029, -29.469)` 画到 `(10.029, -24.469)`，而 `axb` 的 `xlim(6.5, 14.5)`、`ylim(-28.6, -20.6)` 都容不下这个块：左边界 5.029 < 6.5，下边界 -29.469 < -28.6。`clip` 于是把粉色块切在轴边上，贴合 spine 之后看起来就像从边框往外溢。

**改法**：把块画到截断处为止，被截的两条边改成虚线，让「视图到此为止」变成明确设计。

- `x_l = 6.35`、`y_b = -28.35`，`Rectangle` 只画 `[6.35, 10.029] x [-28.35, -24.469]`
- `edgecolor="none"`，四条边手动拆开：mouth face（顶，实线）、右边界（实线）、切边（左 + 底，红色虚线 `ls="--"`）
- 块内加 `box` 标注 `(8.9, -27.55)`，6.0 pt，`#8a3a2e`
- `xlim` 6.5 → **6.2**、`ylim` -28.6 → **-28.9**，顺手把 x 8.3 m : y 8.3 m 配成精确 1:1
- `0.2505 m` 标注 `(7.5, -25.55)` → **`(8.25, -25.35)`**：块左边界从 5.029 收到 6.35 之后，原位置让文字左端被左侧虚线压住

**复验**：脚本自检值不变（`S2 min clearance = 0.2505 m`、`run10 min clearance = 3.4211 m`），只动版式。图 150,819 → 154,486 B（PNG）、47,209 → 47,300 B（PDF）。编译 **7 页 / 184,182 B**，回读 P4：Fig.1 跨栏在顶部、(b) 的两条虚线切口清楚、`0.2505 m` 与 `box` 都落在块内空白处、左右两栏均无溢出。回读 P6 亦正常。

回滚点：`figs_rss.py.bak_boxcut_20261117_223810`（20,115 B）。

**最终 7 页 / 184,182 B。**
"""

s = P.read_text(encoding="utf-8")
if MARKER in s:
    print("already applied")
else:
    P.write_text(s.rstrip() + "\n\n" + MARKER + BODY, encoding="utf-8")
    print("appended ok")
