# -*- coding: utf-8 -*-
"""Append section 11 to RESULT.md (idempotent by MARKER)."""
from pathlib import Path

ROOT = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115")
DOC = ROOT / "RESULT.md"
MARKER = "<!-- FIGREWORK2_20261117_2230 -->"

TEXT = """
## 十一、Fig.1 三栏化：把建筑立面按实测距离归位，并补满 P6

第十节记录的是两栏版（几何 + 判读）。用户随后裁定两件事"都必须完成"：Fig.1 缺建筑背景、P6 下半约四成空白。本节记录这两项的落地。

### 11.1 建筑背景：三条路堵死后改走"单立面"

先确认唯一能拿到真实建筑的数据源是 `campus/lzu_yuzhong.geojson`（50,222 B，122 个 Polygon，WGS84）。以 bbox 中心 `lon0=104.15193 / lat0=35.94337` 做等距投影（`kx=111320*cos(lat0)`、`ky=110540`）后 bbox 为 1667×1021 m，最近建筑中心 `(16.95,-28.53)`、area 1169.7 m²、9 顶点。

三条路的结果，全部做过：

| 路径 | 做法 | 结果 | 判定 |
|---|---|---|---|
| 直接叠加 | 投影后整栋轮廓贴到轨迹旁 | 顶点到轨迹最小距离 10.621 m，但轨迹落在多边形**内部**（d0=0.0006 m） | 图会错位，弃 |
| 沿质心平移 | 沿"最近顶点→质心"方向平移 9.009 m | 平移后 `d = 0.0008 m`（目标 9.0095），S2-only 0.0052 m | 算法失效，弃 |
| 解 USD | 读 `lzu_yuzhong_v3.usd`（9.6 MB PXR-USDC crate） | 本机无 USD 库，二进制不可 grep | 未走 |

结论：**不能声称完整布局真实**。改用单条竖直立面——在 `x_w = S2 在 y∈(-42,-12) 段的最靠右点 + 9.010` 处画一条灰带（`Rectangle` 填 `#e6e6e6`、边 `#9a9a9a` 0.6 lw），竖排 `building` 文字，并用双箭头标出 9.010 m。理由：9.010 是"到最近表面"的实测值，一条立面能把"无人机贴着建筑飞、墙在 9 m 外"直接画出来；整栋轮廓一旦错位反而假。

`x_w` 的语义要在 caption 里说清楚，避免被读成真实校园俯视。最终写法：

> A building facade, set 9.010 m from the off-path's rightmost point, closes the corridor; the arrow spans that gap, which is what G measures.

### 11.2 三栏布局参数

`fig_verdicts`，`figsize=(7.16, 2.30)`，全部 `fig.add_axes` 手排：

| 面板 | 位置 | 窗口 | 要点 |
|---|---|---|---|
| (a) site, to scale | `[0.040, 0.215, 0.2030, 0.700]` | `xlim(2,29.5)`、`ylim(-42.8,-13.5)` | 灰立面带 + 9.010 双箭头（`mutation_scale=9`）+ box + 红点 + 5 m 标尺 |
| (b) the box, zoomed | `[0.264, 0.245, 0.2045, 0.660]` | `xlim(6.5,14.5)`、`ylim(-28.6,-20.6)` | 8 m 见方，让 0.2505 m 间隙占 3% 高度 |
| (c) verdicts | `x0=0.478`，三行 `y=0.745/0.500/0.255` | 满高 | 符号 11.5 / 名称 7.6 / 判读 8.6 / 证据 6.9，分隔线 `y-0.118` |

(b) 从 17 m 窗口收成 8 m 是这一版的关键改动：17 m 下 0.2505 m 只有 1.5% 高度，红点半径比间隙还大，视觉上等于"贴边"；8 m 下间隙有 27 px（400 dpi），"工"字形标注线（竖线 + 两端 0.56 m 宽端帽）才读得出。

### 11.3 本版迭代与已修缺陷

1. 标尺三迁：`(24.2,29.0)@-14` 压灰带 → `(3.4,8.4)@-13.95` 压蓝线 → 最终 `(19.0,24.0)@-19.6`，文字 `(21.5,-20.3)`。
2. (a) 左边距 `0.022 → 0.040`：负号被裁，刻度渲染成 "16/22/28/34/40"；ny 已验负号恢复。
3. 删 (b) 的 `y (m)` ylabel：它与 (a) 的建筑灰带贴邻，观感像"标签落进灰带"。
4. 删 (a) 里指向 box 的 `(b)` 红色引线：必穿蓝线或虚线，(a)(b) 标题已足够说明。
5. 9.010 双箭头 `mutation_scale` 4 → 9，文字移到 `y_w+1.3` `va=bottom`。
6. (b) 的 0.2505 m 由 `annotate` 引线改为工程标注：竖线在 `x=7.7`、端帽 `±0.28 m`、文字 `(7.5,-25.55)` 居中。原引线穿蓝线。

### 11.4 P6 补白

P6 原剩约四成空白。加第三张跨栏图会溢出第 7 页（已验证），只能补正文。三处插入，全部是真论证而非凑字：

| 位置 | 内容 | 依据 |
|---|---|---|
| §IV-E 末 | Table II 的 `---` 双义：S2 是"看不见障碍"，run10 是"真的离得远"，同一格承载两种世界；扫 θ 无法分离 | `threshold_sensitivity.json`：run10 min clearance 3.4211 > θ≤3.0 全部档位 |
| §V-A 末 | authored/runtime 同源的时间戳差别；真实部署里"地图切完后才出现的物体"是常态 | 论证性，无新数据 |
| §V-B | 审计成本不对称：错的 blocked 当天被查，错的 clear 只有坠机才暴露；7 次 gate 决策里 3 次 undecidable 且任务都跑过去了 | `collision_S2b_sensing/summary.json`：`gate_counts{clear:3,blocked:1,undecidable:3}`、`gate_forced=4` |

初版插入后溢出到第 7 页（只多 [16] 一条），合并 §V-B 两段重复表述、删 §V-A 冗余末句，回到 6 页。

另修一处排版：principle 4 的 `cov(S)=(|O∩S|+|F∩S|)/|S|` 被栏边界断成两行，改为文字表述"the fraction of queried voxels that are occupied or known free"。

### 11.5 同步改动

- L167：`places the box and both paths on one scale...` → `places the box, both paths and the nearest facade on one scale, resolves the box mouth, and gives...`
- L172 caption：重写为三段式，含建筑立面说明与 0.2505 m 间隙
- L176：`9.01 m` → `9.010 m`（与表格、图内统一）
- L257：`9.01 m` → `9.010 m`
- L32 摘要：`9.01 m` → `9.010 m`
- L51 contributions：`two report clear passage` → `two report nothing in the way and only the third reads the collision`（原文与 Fig.1(c) 中 P=UNDECIDABLE 不符）

### 11.6 验证

| 项 | 值 |
|---|---|
| 页数 | 6 |
| 文件 | main.pdf 180,800 B |
| MediaBox | 612×792 |
| CropBox | 无 |
| Type3 | 0（TT 6 + T1C 17） |
| label 覆盖 | 7 个 label 全部被 `\\ref` 引用 |
| P4/P5/P6 | 逐页目检，三页均排满，P6 底空白约 5% |

目检口径仍按第十节：**目视 PNG 判断"不重叠"不可靠**，须 PIL 裁面板 + 2× LANCZOS 放大再 Read。(a)(b) 各裁一次 1460×1617 / 1317×1617，Fig.2(a) 裁 2062×1488。
"""


def main():
    text = DOC.read_text(encoding="utf-8")
    if MARKER in text:
        print("already appended, skip")
        return
    if not text.endswith("\n"):
        text += "\n"
    text += "\n" + MARKER + "\n" + TEXT.strip() + "\n"
    DOC.write_text(text, encoding="utf-8")
    print(f"appended, size now {DOC.stat().st_size}")


if __name__ == "__main__":
    main()
