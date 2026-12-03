import io
import os

P = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\RESULT.md"
MARKER = "## 文献数字复核：MPCC++ 与 ViSafe（2026-11-17）"

SEC = MARKER + """

回到已下载的 RSS 原文 PDF 逐字比对 §I Related Work 的两处速度引用。

**MPCC++（RSS 2024，`RSS2024_109_MPCC_time_optimal_flight_safety.pdf`）**

- 摘要原文："the proposed approach consistently prevents gate crashes with 100% success rate, while pushing the quadrotor to its physical limits reaching speeds of more than 80 km/h."
- Fig.1 caption 原文："flies at speeds of more than 80 km/h while consistently preventing gate collisions and achieving 100% success rate."
- 原稿写作 "flies at 80 km/h with 100% gate clearance"，有两处偏差：
  1. 原文是 "more than 80 km/h"，写成 "at 80 km/h" 把下限当成了定值；
  2. 原文 "100% success rate"（不撞门的成功率）被改写为 "100% gate clearance"，而 clearance 是本稿三类判据的核心术语，读者会误以为 MPCC++ 报的是净空量。
- 已改为 "flies at over 80 km/h with no gate crashes"。

**ViSafe（RSS 2025，`RSS2025_02_ViSafe_vision_safety_detect_and_avoid.pdf`）**

- 摘要原文："close rates reaching 144 km/h, ViSafe sets a new benchmark for vision-only autonomous collision avoidance."
- Fig.1 caption 原文："detects an incoming intruder with a 144 km/h closure rate ... provable runtime guarantees."
- 原稿 "vision-only detect-and-avoid with provable runtime guarantees at 144 km/h closing" 与原文字面一致（closing 对应 closure rate，vision-only 与 provable runtime guarantees 均照原文），不改。

**编译验证**：6 页，192,215 B；P1 目检确认新句排版正常、段末 "Our experiment tests it." 未被挤掉；P2 的 144 km/h 句未受影响。
"""

if os.path.exists(P) and MARKER in io.open(P, encoding="utf-8").read():
    print("already appended, skip")
else:
    with io.open(P, "a", encoding="utf-8") as f:
        f.write("\n\n" + SEC)
    print("appended, size =", os.path.getsize(P))
