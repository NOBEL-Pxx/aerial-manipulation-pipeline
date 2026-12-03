"""向主文档追加 9.64：碰撞注入负样本 S2。"""

from pathlib import Path

DOC = Path(r"C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat\Unity授权与双窗验收_2026-11-13.md")

TEXT = """

## 9.64 碰撞注入负样本 S2：第一个"撞了"的证据（2026-11-15 21:31）

**通道。** 零代码改动。`campus_inspection.py:443` 是 `fly(route[0], "Inspect route", watch=not STATIC_MODE)`；`WM_STATIC=1` 时 `watch=False`，gate 与 `observe` 全关，直飞 A* 航线。而第 216–223 行恰在航线正前方 `start + direction × min(28, 0.55·|route[0]−start|)` 创建 `/World/InspectionUnmappedObstacle`，`SetScale(5,5,8)`，中心 z=8.0（覆盖 z∈[4,12]），与巡航高度同层。关掉 gate 必然撞上。

**结果（`collision_S2_static`，权威取自 summary.json / contact_probe.json）。**

| 项 | 值 |
|---|---|
| passed | **False**（项目首个未通过的巡检） |
| contact_events | **200** |
| max_net_force_N | **133.708** |
| 首撞帧 / 末帧 | 2205 / 2407（连续 202 帧，3.37 s） |
| 首撞位置 | [8.763, −24.218, 8.031] |
| 障碍中心（复算） | [7.529, −26.969, 8.000]，沿航线 28.0 m |
| 首撞相对障碍中心 | [1.234, 2.751, 0.031] → y+ 侧面外 0.251 m |
| obstacle_min_center_clearance_m | 0.2502 |
| occupied_voxels / known_free_voxels | 0 / 0 |
| gate_counts | {clear 0, blocked 0, undecidable 0}；events=[] |
| inspection_error_m | 0.048 |

性质是**擦碰**（机体外表面蹭过障碍侧面 0.25 m 处），不是正撞停，也没有穿模。机体擦过后继续完成巡检并返航，所以 `result=reached` 而 `passed=False`。

**三判据在同一份轨迹上的分歧。**

| 判据 | S2 读数 | 说明 |
|---|---|---|
| 感知体素 | 0 帧穿透，但 **n_occ=0** | gate 关导致全程未 `sense()`，判据无数据 |
| 几何真值 | 256 包盒 0 帧内部，建筑最近 9.01 m，71,988 顶点网格最近 3.097 m | 障碍为运行时 Cube，不在 USD，结构性看不到 |
| 接触报告 | 200 事件，峰值 133.708 N | 唯一检出者 |

**一处必须承认的混淆。** S2 里体素为 0 是"没观测"，不是"漏检"。把它说成"体素判据盲区"不成立。本轮能站住的只有两条：几何真值对运行时未建模障碍存在**结构性盲区**（与感知无关）；接触报告能检出这种碰撞。体素判据的盲区性需 S2b（感知开、但拒绝 gate 停车）另测，本轮未做。

**可复现。** 三次独立启动（`_static` / `_visual` / `_final`）的 `flight.npy`（sha `2bea05d5…`）、`contact_probe.json`（sha `80f06a02…`）、`summary.json`（sha `463552a5…`）逐字节相同。

**双窗。** 同开已做到（各 960×540），但同步未验证：Unity 重启后绑定 0.0.0.0:47800 成功（端口归属 pid 43192），全程显示"等待 UDP 状态"，一包未收；Isaac 侧 `[21:28:34] 阶段3只读 UDP 状态流：127.0.0.1:47800 @ 20 Hz` 确认在发。run11 的 `dual_contact_run11.png` 证明该机制本身可用，故障在重启后的接收端。

**对 RSS 的意义。** 现有正向证据（run10/run11）说明"没撞"；S2 首次给出"撞了、接触报出 200 次、两个离线判据仍报 9 m 余量"的反例。这个反例把三级升级从"验收过程"改写成"判据对比"，是 12-04 那 6 页 extended abstract 的实验骨架。下一步 S2b 补齐体素一侧，才能把三者做成干净的三行表。

产物：`r3_collision_inject_20261115\\{PREREG,SPLIT_SPEC,acceptance,RESULT,data_sha}.md/json`、`collision_S2_static\\`（10 文件）、`r3_campus_switch\\dual_collision_after.png`。
"""


def main():
    with DOC.open("a", encoding="utf-8") as fh:
        fh.write(TEXT)
    print(f"{DOC.name} -> {DOC.stat().st_size} B")


if __name__ == "__main__":
    main()
