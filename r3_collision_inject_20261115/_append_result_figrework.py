import io
from pathlib import Path

P = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\RESULT.md")
MARKER = "<!-- FIGREWORK_20261117_1440 -->"

TEXT = """

""" + MARKER + """

## 十、图的重做：从概念信息图到几何加判读（2026-11-17）

**触发**：用户判定「仿真的图不行啊，这效果压根就达不到RSS的标准」。

### 10.1 三条可证实的诊断

1. **旧 Fig.1 是概念信息图，不是实验图。** 三列各给一个判据的符号化表达（P 面板是空白网格加 `0 occupied`、G 面板是一条距离条、C 面板是一条力曲线），每列下方压 24 pt 级的 `PASS / PASS / CRASH`。图里没有任何「实验在哪、多大、怎么飞」的空间信息，正文要读者自己想象那 14 m 的接近段。
2. **旧 Fig.1 caption 与正文矛盾。** caption 写 `$P$ reports \\textsc{clear} because there is no occupancy to contradict it`，而正文 L178 与 §V 都写 $P$ 只能返回 undecidable（0 occupied voxel，空图不是空世界的证据）。前九节自查对齐了 `\\ref`、`\\cite` 与数字，没对齐「图上的判据读数」与「正文的判据读数」。
3. **Fig.2 的 (d) 面板与新 Fig.1(a) 内容重复。** (d) 只占 0.72 份宽，窗口 x 4--14 / y −29~−21 里两条轨迹几乎铺满，信息密度是四个面板中最低的。

### 10.2 数据可行性（结论：可画真实几何，不可画校园背景）

| 候选 | 结论 |
|---|---|
| `flight.npy`（S2 / S2b 两套） | 同坐标系、同起点 `[0,-0,1.30]`，可直接叠加 ✓ |
| `campus_clearance.json` | `single_rows` 只有 60 条，且每条只有 `size_m / min_dist_m / min_frame / z_span`，无中心坐标 → 画不出 256 prim 的布局 ✗ |
| `campus\\lzu_yuzhong_v3.usd` | 9,612,751 B，头部 `PXR-USDC`，二进制 crate 不能 grep，本机无 USD 库 ✗ |
| `campus\\lzu_yuzhong_props.json` | 1081 个 lamp 类物件，非碰撞 prim，坐标量级与轨迹不同 ✗ |
| `campus\\view_yuzhong_top.png` | 真实渲染但是斜透视，地面成旋转菱形，无相机参数不可标定 ✗ |
| `campus\\lzu_yuzhong_top.png` | 东/北 (m) 坐标的 OSM 俯视图，但覆盖 x∈[-1000,1200]，轨迹只占原点附近一小块 ✗ |

因此重做采用「不叠底图，只画可核对尺度的真实几何」：box 是 5×5×8 m 的注入盒，两条轨迹取自实测 `flight.npy`，尺度条 5 m 可现场量。

### 10.3 Fig.1 重写：几何加判读

`figsize=(7.16, 2.10)`，`fig.add_axes` 手排两栏。

- **(a) 俯视，等比**：axes `[0.052, 0.170, 0.190, 0.630]`，`xlim(2.0, 19.5)`、`ylim(-35, -18)`、`aspect="equal"`（数据 17.5×17 m，面板 1.36×1.32 in，1.029 vs 1.028，几乎无 letterbox）。S2b 灰虚 `(0,(4,2))` lw 0.8、S2 蓝实 lw 1.0、box 红框 5×5（填充 `#F6E2DC`，边 RED 0.8）、首接触点 `(8.763,-24.218,8.031)` 红点 ms 2.8 白边 0.5、5 m scale bar 在 `(14,19)` y=-18.9。
- **关键证据是那条平台线**：S2 在 y≈−24.2 处从 x 8.76 横滑到 9.7（撞击后被阻滞），而 box 上界是 −24.469，两者相距 0.25 m。于是「0.2505 m 净空擦过」这张图可以直接量出来，不需要读者相信一个数字。
- **(b) 三行判据，单行铺满**：`x0=0.312`，符号 12.5 pt 粗体彩色、名称 8.2 pt（x0+0.028）、判读 9.2 pt 粗体（x0+0.196）、证据 7.4 pt MUTE（x0+0.372），分隔线 0.6 pt `#e2e2e2` 在 `y-0.120`。三行：`P / perception voxels / UNDECIDABLE / no occupied voxel in 20,575 frames`；`G / static asset / CLEAR / nearest of 256 prims: 9.010 m`；`C / physical contact / BLOCKED / 133.7 N peak; 202 frames in contact`。
- **脚注**一行 6.6 pt 在 y=0.042：`Same vehicle, same box, same route; only the perception flag differs. $G$ returns clear, $P$ returns undecidable; only $C$ reads the world, and only after contact.`
- **(b) 迭代三次**：首版把 evidence 放在判读下方，右侧留出约 35% 空白且两行文字挤在左半；改为单行铺满（12.5/9.2/7.4 pt）后横向用满，字号也放大一档。

### 10.4 Fig.2 三面板

- `add_gridspec(1, 4, wspace=0.74, width_ratios=[0.92,0.98,0.80,0.72])` → `(1, 3, wspace=0.55, width_ratios=[0.95,1.00,0.95])`，删 `ax4` 与 (d) 代码块（留一行注释说明同一几何已放大进 Fig.1）。
- 面板宽从 0.80--0.98 份升到 0.95--1.00 份（约 1.46 / 1.53 / 1.46 in），(a) 的曲线高度也随之抬高。
- **(a) 图例位置**：`upper right` 在旧宽下勉强，面板变宽后与 100 m 驼峰相交 → 改 `loc="lower right", bbox_to_anchor=(0.995, 0.012)`（右下 y<1 区域为空白，曲线右端 21 m 在 log 轴 65% 高度）。
- **(c) 图例**保持 `ncol=1`、6.8 pt；面板变宽后右端余量从约 10% 升到约 20%，不再压右 spine。

### 10.5 caption 与正文同步

- **Fig.1**（tex L172）重写为：`One operating point, two readings. (a) Geometry, to scale: the injected $5\\times5\\times8$ m box (red) sits on the approach; the perception-off path (blue) enters it, and first contact follows at frame 2205, while the perception-on path (grey dashed) clears it. (b) What each criterion returns there: $P$ can only return \\textsc{undecidable}, $G$ returns \\textsc{clear} on a nearest prim 9.010 m away, and only $C$ reads the world---after contact.` 这句同时修掉了 10.1 里的第 2 条矛盾。
- **Fig.2**（tex L251）删去末句 `(d) The approach, top down: ...`，其余保留。
- **正文 L167**：`Fig.~\\ref{fig:verdicts} shows the three verdicts at frame 2205.` → `Fig.~\\ref{fig:verdicts} places the box and both paths on one scale, and gives what each criterion returns at frame 2205.`（原措辞只描述了三列判据，与新图的 (a) 几何不符）。

### 10.6 踩坑

- **`fig.text` 不支持 LaTeX 宏**：`\\textsc{clear}` 会原样渲染成字面 `\\textsc`；只有 `$...$` 数学可用。判读文字因此全部改用大写字母本身。
- **脚注与 x 轴标签串行**：footnote 6.6 pt 与 xlabel 7.0 pt 在 2.10 in 高的图里只隔 25 px（400 dpi），印在页上就是同一行。删掉 (a) 的 `x (m)`（俯视图已有刻度，y 轴带单位）后间距恢复到 0.092 图高。
- **目测「不重叠」已错两次**：一次是 (a) 图例压驼峰，一次是 (b) 右半空白。两次都要 PIL 裁面板加 2× LANCZOS 放大才看出来，看图就读原图会漏。

### 10.7 验证

- 编译 `main.pdf`：**6 页 / 177,451 B / MediaBox 612×792 / 无 CropBox**；字体 Type3 = 0（TrueType 6、Type1C 17），符合「无 Type-3」这条硬约束。
- P4 目检：Fig.1 跨栏满宽，(a) 几何与 (b) 三行读数完整，脚注不再与轴标签相交；TABLE II 与 §IV-E--F 未被挤压。
- P6 目检：Fig.2 三面板，(a) 图例在右下不压曲线，(c) 图例不压右 spine，caption 三行。
- 图脚本自检：`S2 min clearance = 0.2505 m`、`run10 min clearance = 3.4211 m` 与 `_diag_clearance.py` 独立复算一致。
- 产物：`fig2_three_verdicts.png` 153,891 B / `.pdf` 47,248 B；`fig4_clearance_timeline.png` 171,945 B / `.pdf` 41,891 B。
"""

with io.open(P, "a", encoding="utf-8") as f:
    if MARKER in P.read_text(encoding="utf-8"):
        print("already appended, skip")
    else:
        f.write(TEXT)
        print("appended", len(TEXT), "chars")
print("size now:", P.stat().st_size, "B")
