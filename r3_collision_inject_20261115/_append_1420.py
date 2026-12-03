from pathlib import Path

P = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\RESULT.md")
MARKER = "<!-- NUMERIC_AUDIT_20261117 -->"

P1 = """
### 14.20 数字自洽性总检：一处索引错位、三条净空区间、五处文本缺陷

用户要求「先扫一遍全部数字出现位置」再逐条改。这轮把全稿每个带单位的数字都回到数据文件核了一遍，扫出八处问题，分两类。

**一、净空区间的三条表述互相矛盾，根因是一处索引错位（本轮最重要）**

全稿对接触期净空有三种说法，彼此矛盾：

- L172：`0.25--0.28 m for all 202 contact frames`
- L254：`oscillates in a 0.28--0.39 m band`
- L259 caption：`0.25--0.39 m through contact`

第一次核对按 `flight.npy[2205:2408]` 直接切片，得 min 0.2817 / max 0.3945，于是判「接触期实为 0.28--0.39，L172 错」。**这个结论是错的。**

根因：`flight.npy` 不从仿真第 0 帧开始记录。`collision_matrix.json` 记首次接触 `frame 2205, pos [8.763,-24.218,8.031]`，而 `flight.npy[1974]` 恰好逐位等于这个位置——说明 **npy 索引 = 仿真帧号 − 231**。按仿真帧 2205--2407 正确换算为 npy [1974, 2176] 重算：

| 区间 | 帧数 | min | max | mean |
|---|---|---|---|---|
| 接近 sim 1974--2204 | 231 | 0.2625 @2204 | 3.6622 @1974 | 1.9625 |
| 接触 sim 2205--2407 | 203 | **0.2505 @2205** | **0.2817 @2377** | 0.2791 |

**最小值 0.2505 恰好落在首次接触帧本身**，接触期全程 0.25--0.28。**L172 的区间是对的，错的是它的帧号与叙述；L254 与 L259 才是要改的。**

定案后三处：

- **L172 整句重写**：删掉 `(frame 1974)`、`231 frames later`、`0.2510 m`、`under a millimetre apart`；改为「最小值出现在首次接触帧，最近点与碰撞点是同一瞬间」，加「机体半径 0.25 m，冲击瞬间几何间隙 0.5 mm、为正，净空判据会把它读成近距擦过」，加「202 接触帧内不超过 0.2817 m」。论点由两点距离极近，升级为几何说没碰到、力传感器说碰到了，完全由数据支撑。
- **L254**：`oscillates in a 0.28--0.39 m band` 改为 `holds a 0.25--0.28 m band`。oscillates 也不准——mean 0.2791 贴上界，接近单调上升。
- **L259 caption**：`0.25--0.39 m` 改为 `0.25--0.28 m`

**教训**：`clearance_runtime_barrier.json` 的 `min_frame: 1974` 是 **npy 索引**，不是仿真帧号；正文其他帧号（2205、2356、2407）都是仿真帧号。**同一份材料里混用两套编号**，是这三条矛盾的真正来源。`_contact_band.py` 已固化 `OFFSET = 231`，每处输出同时标注 sim 与 npy。
"""

P2 = """
**二、五处文本缺陷（数据对，叙述错）**

| 位置 | 原文 | 实测 | 修法 |
|---|---|---|---|
| Table I 表头 | `Frames in` | 原意指 inside，读起来像被截断 | 改 `Inside` |
| L168 | `0.25 m outside the barrier's y+ face` | 0.2505 | 改 `0.2505 m` |
| L174 | `9.008--9.010 m`（配 `0--60 deg`） | 15 度那例 **131.67 m**（航线离开该建筑） | 加 `at four of five angles` |
| L176 | 列 `16, 20, 24 and 34 m` 加 3 档侧移共 7 例，却称 seven of eight | 实有 5 档距离（含 28 m 基准） | 补 `28` |
| L178 | `151 to 164 m` | 150.48--164.30 | 改 `150` |

**三、全部复核通过的数字**

- Table I：9.010 / 0.2505 / 0.2502 / 0.0003（0.250523 与 0.250187 之差 0.000323）
- L184：9.010 m、3.10 m（`campus_mesh_clearance.json` n_points=71,988、min_dist=3.0966）
- L174 峰值 51.9--207.4 N：实测 15/30/45/60 度 = 207.41 / 127.14 / 54.70 / 51.86
- L174 最低 0.250--0.279 m：0.2500(30 度) 至 0.2791(15 度)
- L176 八例净空：0.24994/0.25003/0.24999/0.25019/0.24997/0.24998/0.25003 全落 0.250；+4.0 m 那例 0.30936 落 0.309，八例全 200 接触
- L178 四 facade：0.2502/0.2499/0.2500/0.2499，spread 0.3050 mm 落 0.3 mm，全 200 接触
- L200：3.4207 m（`collision_matrix.json` S0/S1）；coverage 0.449、predicted 0.680 m（`summary.json` initial_prediction）
- L232：theta=0.25 为机体半径、theta=3.42 为 run10 最小值
- L240：frame 2356、`[9.302,-24.187,8.032]` 与 `flight.npy[2125]` 逐位一致
- L250：164 occupied / 1,330 free（`collision_matrix.json` voxels_n=164）
- L254：120 m transit，全飞行 max 119.3968 m
- L265：131 m（接触帧最近资产）
- L290：1.81 m（prox2 挡停）
- L295：0.309 m（+4.0 m 侧移）

**四、改后验收**

7 页 / **184,102 B**，无溢出。回读 P3：Table I 四列表头完整、L168 的 `0.2505 m` 落在行内、重写段结束在左栏底、IV-B 从右栏起。回读 P4：`at four of five angles` 自然换行成独立行，三段均未溢出。

**最终 7 页 / 184,102 B。**
"""

s = P.read_text(encoding="utf-8")
if MARKER in s:
    print("already applied")
else:
    P.write_text(s.rstrip() + "\n\n" + MARKER + P1 + P2, encoding="utf-8")
    print("appended ok")
