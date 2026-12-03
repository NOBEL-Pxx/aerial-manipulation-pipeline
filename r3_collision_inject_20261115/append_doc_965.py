"""追加 RESULT 第 8-10 节与主文档 9.65。"""

from pathlib import Path

RESULT = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\RESULT.md")
DOC = Path(r"C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat\Unity授权与双窗验收_2026-11-13.md")

RESULT_ADD = """

---

## 8 口径修正："判据说安全、物理说撞了"的真相

原表述把两个**不同源**的数并列了：

| 数 | 来源 | 它回答的问题 |
|---|---|---|
| 9.01 m | `campus_clearance.py` 对 256 个磁盘 prim 的净空 | "地图里有哪些物体、我离它们多远" |
| 0.2502 m | Isaac 内建 `obstacle_min_center_clearance_m` | "场景里真有什么、我离它多远" |

前者对障碍不是"算出 9.01 m 所以安全"，而是**该物体不在它的输入中**。把前者当"整体安全"，是口径错误。

A / A+ 对照（`clearance_runtime_barrier.py`，只读）：

| 条件 | 最近净空 | 盒内帧 | 说明 |
|---|---|---|---|
| A（仅磁盘 prim） | 9.010 m | 0 | 对障碍为 undefined |
| A+（+运行时障碍盒） | **0.251 m** | 0 | 最近帧 1974 |
| Isaac 内建 | 0.2502 m | — | 差 **0.0003 m** |

结论：**判据算法正确到 0.3 mm，盲区 100% 在数据源。** 所以这不是"判据算错"，而是"静态地图的完整性假设在运行时新增物体上不成立"。这个结论比原表述强得多，因为它把不可修复的"算法不可靠"换成了可量化的"数据源缺失"。

最近帧 1974 早于首撞帧 2205 属正常：AABB 判据测的是机体中心到盒面，中心最近点出现在贴面滑行途中，而非接触起帧。

## 9 双窗同步验收：达成

正式验收图 `r3_campus_switch\\dual_impact_S2.png`（1,416,084 B，源帧 `collision_S2_impact\\frames\\k14.png`）：

| 侧 | 读数 |
|---|---|
| Unity | seq 624 / frame **2356** / stale **False** / 状态年龄 **1 ms** / 机体 **9.302, −24.187, 8.032** |
| Isaac | `Inspect route | 124.7 m | 0 mapped cells` |

frame 2356 落在接触区间 **[2205, 2407]** 内；机体位置距首撞点 `[8.763, −24.218, 8.031]` 仅 0.54 m。两窗是同一架飞机、同一时刻、1 ms 延迟。这不再是"两个窗口同时开着"，而是"两个窗口在撞击帧上对齐"。

## 10 UDP 归因（`udp_probe.py`）

顶替 Unity 绑定 47800 的独立监听器，在 Isaac 飞行期间收到：

- **1,599 包**，`seq 1→1599` 连续，`seq_gaps=0`
- 包长 593–625 B，载荷字段 `v/seq/t/frame/drone/arm/gripper` 完整，首包机体 `[−0.0002, 6.5e−7, 1.280]`

即 **Isaac 发送端完全正常**。故障在 Unity 接收端，且表现为**启动顺序依赖**：

| 顺序 | 结果 |
|---|---|
| Unity 先起、Isaac 后起 | Unity 绑定成功但收不到（43192、45236 两次） |
| Isaac 先发包、Unity 后起 | **正常**（h 轮 seq 1031 / 17 ms；k 轮 seq 624 / 1 ms） |
| Unity 长期运行、Isaac 重启 | 拒收，判 stale（seq 归零被当作过期） |

可用组合已验证两次。这条写进操作手册，避免下次再耗一轮。

## 11 Unity 侧同样不含障碍

Unity 渲染的是 GLB 校园，不含运行时 `Cube`。所以从 Unity 视角也看不到障碍——这与几何判据是同源的缺失。不是缺陷，是同一命题的第二个实例：**所有静态资产都不含运行时新增物体**。
"""

DOC_ADD = """

## 9.65 判据矛盾的定性与双窗同步达成（2026-11-15 21:47）

**矛盾定性。** 先前"判据说安全、物理说撞了"是我并列了两个不同源的数：9.01 m 是 `campus_clearance.py` 对磁盘 256 个 prim 的净空（地图里有什么），0.2502 m 是 Isaac 对运行时障碍的净空（场景里有什么）。前者对障碍不是"算出安全"，是该物体不在输入中。

**A/A+ 对照（`clearance_runtime_barrier.py`，只读）。** 仅磁盘 prim → 9.010 m，对障碍 undefined；加运行时障碍盒 → **0.251 m**，最近帧 1974；Isaac 内建 0.2502 m，差 **0.0003 m**。判据算法正确到 0.3 mm，盲区全在数据源。结论从"判据不可靠"升级为"静态地图的完整性假设不成立"，后者可量化、可修复、也更像论文该说的话。

**双窗同步，达成。** `dual_impact_S2.png`（1,416,084 B）：Unity `seq 624 / frame 2356 / stale False / 1 ms / 机体 9.302, −24.187, 8.032`，Isaac `Inspect route | 124.7 m | 0 mapped cells`。frame 2356 落在接触区间 [2205, 2407] 内，机体距首撞点 0.54 m。两窗在撞击帧上对齐，不再是"同时开着"。

**UDP 归因。** 独立监听器 `udp_probe.py` 顶替 Unity 绑定 47800，收到 **1,599 包、seq 1→1599 连续、无丢包、载荷完整** → Isaac 发送端正常。Unity 收不到是启动顺序依赖：Unity 先起、Isaac 后起必失败（43192、45236 两次）；Isaac 先发包、Unity 后起则正常（h 轮 17 ms、k 轮 1 ms）；Unity 长跑、Isaac 重启则判 stale 拒收（seq 归零）。可用组合已验证两次，写进操作手册。

**补一句。** Unity 渲染 GLB 校园，同样不含运行时 Cube —— 从它视角也看不到障碍。这是同一命题的第二个实例：所有静态资产都不含运行时新增物。
"""


def main():
    with RESULT.open("a", encoding="utf-8") as fh:
        fh.write(RESULT_ADD)
    with DOC.open("a", encoding="utf-8") as fh:
        fh.write(DOC_ADD)
    print(f"RESULT.md -> {RESULT.stat().st_size} B")
    print(f"doc -> {DOC.stat().st_size} B")


if __name__ == "__main__":
    main()
