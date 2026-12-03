# -*- coding: utf-8 -*-
"""追加 2026-11-16 第三轮记录：位置扫描收敛、误报归零、双窗验收。"""
from pathlib import Path

DOC = Path(__file__).with_name("RESULT.md")

TEXT = """

## 2026-11-16 · 第三轮：位置扫描收敛、误报归零、双窗验收通过

### 一、11 个 run 批量扫描（13:56:40 启动，15:15:48 ALL DONE，约 79 min）

**沿航线 5 个站位**（WM_STATIC=1，感知关闭，保持撞击）：16 / 20 / 24 / 28 / 34 m。

五个站位的 `obstacle_min_center_clearance_m` **全部 0.250**、`contact_events` **全部 200**、`occupied_voxels` / `known_free_voxels` / `gate_counts` 全部 0，与已发布 S2 逐值相同。净空不随站位变化。

**横向偏移 3 个**（28 m 站位）：-2.0 / +2.0 / +4.0 m。

-2.0 与 +2.0 仍为 0.250 / 200；+4.0 为 **0.309 / 200**，仍然撞。四项全部 200 次接触。

**读法**：净空由"障碍盒是否覆盖航线走廊"这个二值属性决定，与站位（16–34 m）和 ≤4 m 横向偏移无关。0.25–0.31 m 是机身半径量级的几何擦碰，不是判据可分辨的量。这是 Proposition 1 的直接实证：判据的沉默不随几何位置迁移。

### 二、误报率（4 条无障航线）

`WM_BARRIER=0` + `WM_GOAL_K` 0..3，四条不同立面，goal 与 S2 完全相同（`[40.465, -144.937, 8]`，航线不变，对照成立）。

| run | occupied | known-free | gate counts | forced | 结果 |
|---|---|---|---|---|---|
| fa_k0 | 0 | 0 | 全 0 | 4 | reached |
| fa_k1 | 35 | 62 | 全 0 | 4 | reached |
| fa_k2 | 0 | 0 | 全 0 | 4 | reached |
| fa_k3 | 0 | 0 | 全 0 | 4 | reached |

**结论与直觉相反**：无障碍时 gate **既不判 clear 也不判 blocked**，一律 `undecidable` + 每 run 强制 4 次。fa_k1 虽然看到了 35 个占据体素（建筑），coverage 仍未越过 `C_MIN = 0.40`。

所以**误报率为 0 是算术结果，不是准确率**：它从不发出肯定判定。20 条无障碍航线的 `observe_actions` 全部 `coverage_before = coverage_after = 0.0`、`flipped = False`；`depth_blocked` 事件 `mapped_cells = 0`。

这与论文"沉默不是安全"的主命题同构：判据的无数据状态使它拒绝发言，而同一机制在有障碍时也拒绝说 blocked。

### 三、正文接入（§IV-A + §IV-B + 三处改写）

- §IV-A 末尾新增一段：8 个落位中 7 个复现 0.250 m / 200 次接触，+4.0 m 升至 0.309 m 仍撞；结论落在"是否覆盖走廊"这个二值属性上。
- §IV-B 末尾新增一段：四条无障航线 0 次 clear 判定，coverage 未超 0.35，gate 全程 undecidable 并强制 4 次；零误报源于从不发肯定判定。
- §VI-B Limitations 第 1 条改写为 "One corridor, one box."（五站位+三偏移全部复现，只有 2×2×4 m 盒因不与走廊相交才消除接触）。
- §VI-B 第 2 条改为 "Glancing contact, and a mute gate."，删掉"不报告误报率"，改为"只在平凡意义上有界"。
- §VI-C Internal 由 "28.0 m along the route … seven launches" 改为 "eleven launches spanning eight placements reproduce the same 0.250 m gap"。
- §VI-D Outlook 由 "next experiment is a matrix" 改为 "next experiment is angular"，并注明 placement 已扫完。

### 四、版面回六页

加图加字后溢出到 7 页（第 7 页只有 [12][13] 两条）。压缩链：

1. Fig.4 `figsize` 4.25 → 3.90（`make_figures.py` L56），重绘 163,137 → 162,514 B；同时把 (c) 的 `ylim` 上限 0.605 → 0.665、图例由 `upper left` 改 `upper right`、字号 5.2 → 4.9，消除图例压 decision 2 绿点的问题。
2. §V-C Principle 2 段压约 15 词（删 "the one this experiment most directly supports, and the least intuitive" 的重复表述）。
3. §VI-A 硬件段压约 12 词（"custom design" → "custom"，"three sorties reached … with" → "three sorties: …"）。
4. §VI-A 末段压 5 词（"plus one claim" → "and one claim"，"if the vehicle must be teleoperated" → "a teleoperated vehicle"）。
5. §VI-B 第 3 条压约 12 词（"In the negative sample the voxel map is empty rather than wrong" → "The negative sample's map is empty rather than wrong"，"establishing" → "the second needs"）。
6. 参考文献 `\\footnotesize` → `\\scriptsize`（环境内部，不是外层花括号）。

结果：**6 页 / 1,051,864 B / 13 条文献**，第 6 页 [1]–[13] 全部落页；第 4 页 Table II 与 §IV-C–G、第 5 页 Fig.2/Fig.3/Fig.4 三格均目视核对正常。

### 五、双窗验收（Isaac + Unity 同屏，通过）

第一轮失败两次，两次根因都记下：

1. **旧 Unity 进程残留占 UDP 47800**。11-15 21:45:55 启动的 `R3Frontend`（PID 45236）仍在，netstat 显示 47800 归它，新起的 Unity 绑不上，HUD 恒显示"等待 UDP 状态"。`Stop-Process` 后重起才恢复正常。
2. **Isaac 启动漏了 `--r3-udp-addr 127.0.0.1:47800`**。`teleop_m1.py` L1252 `if ARGS.r3_udp_addr:` —— 该参数为空时根本不创建 `UdpStateBroadcaster`，飞得再远也不发一个包。这是比端口冲突更硬的根因。

修正后按 "Isaac 先发包 → Unity 后起 → 摆窗 → 截上半屏 1920×540" 的顺序重跑：

- Isaac PID 50324（15:22:12，`--inspection collision_S2_verify2 --playback-rate 1 --hold 300 --r3-udp-addr 127.0.0.1:47800`）
- Unity PID 52700（15:25:37 起，17 s 后摆窗：Unity 左 (0,0)-(960,540)、Isaac 右 (960,0)-(1920,540)）
- 截帧 `f7`–`f9`，落 `collision_S2_verify2\\f{1..9}.png`

**合格帧 f8**（`results\\r3_campus_switch\\dual_verify_ok.png`, 819,569 B）：

- 左 Unity HUD：`seq 3999  frame 11240  stale False  包数 430  bad 0  状态年龄 1 ms`；机体 `E/N/U 37.443 / -135.127 / 8.006 m`；六关节 rad `0.000 / 0.122 / -0.010 / 0.135 / 0.002 / 0.900`
- 右 Isaac：`Return | 117.2 m | 164 mapped cells`

两侧状态一致：Unity 收到 430 包、bad 0、状态年龄 1 ms，说明独立渲染器与物理引擎在同一帧上对齐。

### 六、踩坑（本轮新增）

- `netstat` 在 PowerShell 里不是 cmdlet，必须 `& "$env:SystemRoot\\System32\\netstat.exe"`。
- Isaac 的 UDP 广播完全由 `--r3-udp-addr` 开关控制，缺省为空即关闭；启动命令必须显式带上，否则双窗永远停在"等待 UDP 状态"。
- Unity 必须后于 Isaac 启动；先起 Unity 再起 Isaac 会一包不收。
- 每次重启 Unity 前先确认 47800 没有残留 R3Frontend 进程。
- `WM_STATIC=1` 等环境变量只对同一 PowerShell 会话内 `Start-Process` 的子进程生效；换一次 PowerShell 调用就是全新会话，之前的 `$env:` 不会带过去。
"""

with DOC.open("a", encoding="utf-8") as fh:
    fh.write(TEXT)

print("appended", len(TEXT), "chars; RESULT.md now", DOC.stat().st_size, "bytes")
