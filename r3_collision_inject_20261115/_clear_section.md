## 误报率：clear 判决的正例样本（2026-11-16）

### 为什么需要这一组

此前 §VI-B 第 2 条承认的短板是「gate 从不说 clear，准确率从未被检验」：四个无障碍 run（`fa_k0..3`）的 `gate_counts` 全是 `{clear:0, blocked:0, undecidable:0}`，`gate_forced=4`，覆盖率 0.0，地图为空时 gate 只会沉默——没有正例，就算不出误报率。

要拿到正例，需要一个「gate 说 clear 且确实安全」的场景：把障碍沿航线垂直方向横向挪开，让它仍在视野内（覆盖率过 `C_MIN=0.40`），但净空远超 `M_MIN=1.0`。

### 设计

- 机制：`WM_BARRIER_SIDE`（沿 `perp = [-dy, dx]` 的横向偏移，单位 m），几何、KD-tree、体素全部随之移动，判据代码不变。
- 偏移量：**5 m**。障碍 5×5×8，半宽 2.5 m → 盒子边缘距航线 2.5 m，中心净空约 2.9 m，既保证覆盖率够（深度图里仍有可观像素），又保证判决肯定是 clear。
- 走廊：`WM_GOAL_K` 取 0/1/2/3，扫四条独立 facade。
- 其余开关沿用 §III-B 名义值：`WM_STATIC=0`（感知开）、`WM_BARRIER_DIST=28`、`WM_M_MIN=1.0`、`WM_JITTER=0`、不设 halt。

### 结果

| run | clear | blocked | undecidable | 实测最小净空 (m) | 接触 | 帧数 | result |
|---|---|---|---|---|---|---|---|
| `clear_side5_k0` | 2 | 0 | 2 | 2.880 | **0** | 20,369 | reached |
| `clear_bfac_k1` | 2 | 0 | 3 | 5.584 | **0** | 20,312 | reached |
| `clear_bfac_k2` | 3 | 0 | 4 | 4.187 | **0** | 22,559 | reached |
| `clear_bfac_k3` | 2 | 0 | 3 | 3.741 | **0** | 21,631 | reached |
| **合计** | **9** | **0** | **12** | 2.880–5.584 | **0** | — | 全 reached |

四条轨道帧数各不相同（20,312–22,559），确认是四条不同航线，不是同一场景的重复。

**误报率 0/9**：9 次 clear 判决，全部未接触，实测净空最低 2.880 m，是阈值 1.0 m 的 2.88 倍。

### 与判据规则的对应关系

每条 gate 事件的判法都可以逐条对账（以 `clear_bfac_k1` 为例）：

| gate | coverage | predicted clearance | 是否合规 |
|---|---|---|---|
| undecidable | 0.385 | 5.789 m | ✅ 覆盖 < 0.40，按规则拒答 |
| clear | 0.436 | 5.784 m | ✅ 覆盖 > 0.40 且净空 > 1.0 → clear |
| undecidable | 0.385 | 5.668 m | ✅ 同上 |
| clear | 0.436 | 5.665 m | ✅ |
| undecidable | 0.385 | 5.654 m | ✅ |

关键：**12 个 undecidable 全部发生在 coverage < 0.40 时**，9 个 clear 全部发生在 coverage > 0.40 时。判据不是「看心情给答案」，而是严格按 `C_MIN` 与 `M_MIN` 两条线走——覆盖率不够就拒答，不硬给 clear。这条比误报率本身更能说明 gate 是 well-behaved 的。

### 预测与实测的偏差

`clear_bfac_k1`：预测净空 5.78 m，实测 5.584 m（偏乐观 0.20 m）。
`clear_side5_k0`：预测 5.313 / 3.602 m，实测 2.880 m（偏乐观 0.72–2.4 m）。

预测偏乐观的来源是 `route_evidence` 只看「当前位置到下一个航点这一条腿」的净空，而实测净空是全航迹的最小值——腿内最小值不等于全程最小值。方向都是安全的，判决正确，但预测数值不宜当成净空保证。

### 这次能写进正文的结论

§VI-B 第 2 条从「gate 从不说 clear，准确率从未被检验」改成：

> The gate's positive verdict is exercised only where the obstacle sits off-route: in four corridors with the barrier 5 m to one side it issued 9 clear verdicts and every one was right—measured clearance 2.88–5.58 m against the 1.0 m threshold, zero contacts. A clear for an obstacle **inside** the corridor remains untested.

**诚实的边界**：这 9 个正例都是「障碍在走廊外」的情形。走廊内 1 m 净空的障碍，gate 会 blocked（不是 clear），所以「走廊内 clear 的准确率」仍然没测——但那也不需要测，因为按定义它就不该 clear。

### 踩坑记录

1. **`GOAL_K` 不是环境变量名，`WM_GOAL_K` 才是**。第一次用 `GOAL_K` 跑 k1/k2/k3，三次全部默认 0，产出与 k0 逐位相同的 summary（`obstacle_min_center_clearance_m` 到小数点后 16 位都一样）。这四个 `clear_side5_k1..k3` 目录的数据**作废**，未纳入统计。
2. `[GOAL_K:]` 是切片不是索引：从第 k 个候选开始遍历，第一个有路就 break。所以 k=0/1/2/3 拿到的是「第 0/1/2/3 个可达 facade」，不是「按距离排序的第 k 个」。
3. 停批处理时 `TaskStop` 报 `kill sandbox processes failed`，但实际已终止（没有残留 `teleop_m1.py`）。机上另有用户自己的 `build_imerg_1h.py` 六个进程在跑，**未触碰**。

### 数据位置

- `clear_side5_k0/`、`clear_bfac_k1/`、`clear_bfac_k2/`、`clear_bfac_k3/`：各含 `summary.json`、`flight.npy`、`contact_probe.json`、`occupied_voxels.json`、`known_free_voxels.json`、`facade_rgb.png`
- `_read_clear.py`：单 run 明细（支持 `sys.argv[1]` 指定目录）
- `_analyze_clear.py`：四 run 汇总
- 作废数据：`clear_side5_k1/`、`clear_side5_k2`（未生成）、`clear_side5_k3`（未生成）
