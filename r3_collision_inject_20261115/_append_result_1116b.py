"""Append the second 2026-11-16 round to RESULT.md."""
import os

DOC = os.path.join(os.path.dirname(os.path.abspath(__file__)), "RESULT.md")

TEXT = """

---

## 2026-11-16 · 第二轮：Fig.3 观测足迹、Fig.4(c)、版面回六页

### 1. Fig.5 的位置决策（改了两处落位）

原计划单列一张 Fig.5。实测 3.4 inch 单栏装不下两格横排：`ax.set_aspect("equal")`
与 `tight_layout` 冲突，标题被裁、两格标签重叠、整图变形（1223x630）。

改为两处落位，比单列一张图更省版面：

- **体素点云并入 Fig.3**：`fig_traj` 读 `collision_S2b_sensing` 的
  `occupied_voxels.json`（164 点）与 `known_free_voxels.json`（1330 点）；
  灰 `#d4d4d4` s=0.55（已知空闲），橙 `#d9603b` s=2.0（占据）。
  `fig3_trajectories.png` 84,840 B -> **88,503 B**。
  读数：橙点集中在障碍盒**西南两面**（x 5.25、y -29.25 一带），
  是真实的部分观测，不是全盒覆盖。
- **覆盖率抖动并入 Fig.4 作 (c)**：`fig_timeline` 从 `(2,1)` 改 `(3,1)`，
  `figsize=(3.4,4.25)`、`height_ratios=[1.1,0.95,0.8]`。
  数据是 S2b 的 7 次 gate 决策：coverage 0.4487 / 0.5385 / 0.3974 / 0.4359 /
  0.3205 / 0.4231 / 0.3590，对应 blocked / clear / undecidable / clear /
  undecidable / clear / undecidable；`C_min=0.40` 虚线。
  标题 `(c) One segment, alternating verdicts`。
  `fig4_clearance_timeline.png` **139,460 B**、`.pdf` **34,867 B**。

### 2. 三处渲染调试（都记录，便于复现）

1. `GREEN` 未定义 -> `NameError`；全部改回字面 `"#2e7d32"`（两处）。
2. (a) 的 "no verdict issued here" 与 "min 0.25 m" 在变高后挨得过近；
   x 从 `0.62*len` 改 `0.72*len`。
3. (c) 图例压住 decision 2 的绿点（0.538）；`ylim` 0.57 -> 0.605，
   并把 `C_min` 文字移到 `len(gates)-0.4` 右侧。

### 3. 正文接入

- Fig.4 图注加 `(c) Coverage the gate read on one segment with perception on:
  the verdict alternates as coverage crosses $C_{\\min}=0.40$.`
- Fig.3 图注加 `Dots are the voxels the perception-on run had observed
  (grey free, orange occupied).`

### 4. 版面：1.00 MiB / 7 页 -> 6 页

加 (c) 后先溢出到 7 页（仅 [13] Kunapuli 一条）。压回手段（净 -35 词）：

- §IV-F : `A negative sample that cannot be recomputed is not evidence,
  so this is a requirement, not a convenience.` -> 删后半句。
- §III-B : `so it is in the vehicle's path, at the altitude flown, and in
  the physics scene` -> `so it sits in the path, in the physics scene`；
  `This is not an adversarial construction. It is the ordinary case of`
  -> `This is not adversarial: it is the ordinary case of`。

结果：**6 页**，`note: Writing main.pdf (1.00 MiB)`。

### 5. 多位置扫描（进行中）

`sweep_barrier.py` 串行 11 run：7 个多位置/横向偏移（`WM_STATIC=1`，保持撞）
+ 4 个无障误报航线（`WM_STATIC=0` + `WM_BARRIER=0` + `WM_GOAL_K` 0..3）。
新增开关 `WM_BARRIER_DIST` / `WM_BARRIER` / `WM_GOAL_K`，
并把 `settle_clears()` 里最后一处硬编码半宽 `[2.5,2.5,4.]` 参数化为
`np.array(BARRIER_SCALE)/2.`（不参数化则 measured 全错）。

已完成的第 1 个 run（`b_dist16`，障碍沿航线 16 m 而非 28 m）：
`obstacle_min_center_clearance_m = 0.250`、`contact_events = 200`、
`occupied_voxels = 0`、`known_free_voxels = 0`、`gate_counts` 全 0。

读数：沿航线平移障碍不改变任何数值——飞机沿直线飞，两个站位都在同一条直线上，
净空仍由机身半径决定。这与 Proposition 1 的推论一致：
位置不是判据的新信息源。
"""

with open(DOC, "a", encoding="utf-8") as f:
    f.write(TEXT)
print("appended", len(TEXT), "chars ->", DOC)
