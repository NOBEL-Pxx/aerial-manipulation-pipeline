"""追加风格重写轮记录到 RESULT.md。可重复执行（幂等，按章节标题去重）。"""
import pathlib
import os

DOC = pathlib.Path(__file__).with_name("RESULT.md")
HEAD = "## RSS 风格重写（第 1 版）"
BODY = """## RSS 风格重写（第 1 版）

参照 ViSafe (RSS 2025, `RSS2025_02`) 与 certifiably-correct mapping (RSS 2025,
`RSS2025_07`) 的版面与行文重写一版。改动逐条：

1. 删除 `IEEEkeywords` 整块——两篇参照论文均无 Index Terms。
2. Intro 前加领域起手段：
   "Autonomous aerial inspection is limited less by flight than by acceptance.
   The field has invested heavily in the flight—planners that guarantee clearance
   along a path, occupancy maps fused fast enough for onboard use, collision
   checkers fast enough for the control loop—and little in the criterion that
   closes it: the function deciding whether the vehicle cleared an object it was
   not told about."
   原首段压为 "An aerial vehicle is judged at three different times by three
   different things."（保留三段判据的骨架，去掉与新起手段重复的铺垫）。
3. Abstract 压约 40 词（`test the consequence on the case where...` →
   `test the case where...`；`falsifiability argument that explains this
   structurally, ... state four requirements for acceptance criteria` →
   `falsifiability argument, ... state four requirements`）。
4. Related Work 五段逐句压缩：These raise→All raise；tests that assumption
   directly→tests it；closest work to ours→closest work；synthesized from→from；
   once the comparison protocol is made symmetric→once the comparison is
   symmetric；both extend…both draw…and both are→extend…yet both draw…and are。
5. Fig.4 (b) 标题由 "Impact window: clearance and contact force" 缩为
   "Impact window"——原标题长度与右轴竖排 "Net force (N)" 重叠。
6. Fig.4 (a) 的 `$M_{\\min}=1.0$ m` 标注从 x=0.90/y=1.42 移到 x=0.42/y=1.42
   （原位置压在右侧曲线下降段），图例加 `framealpha=0.85`。

编译结果：**6 页 / 1,025,614 B**，[1]–[13] 全在第 6 页。

版面形态说明（IEEEtran conference 首页固有，不是缺陷）：Abstract 在左栏，
正文流从左栏续接，首页左栏底部约 175 pt 留白，第 6 页文献之后约 80 pt 留白。
即总内容略短于 6 页上限，未溢出。

仍未做（如需继续）：
- Related Work 目前是 `\\subsection*{}` 无编号小节。ViSafe 用编号 `II. RELATED
  WORK`，certifiably 那篇不设独立节；两种都属 RSS 常见写法，当前取后者。
- Abstract 宽度保持 IEEEtran 默认（左栏）。ViSafe 单栏、certifiably 全宽，两篇
  本身不一致，故未强行改。
- Fig.2 左上角内嵌 Unity 窗口标题栏 `r3_unity_frontend_v2` 未裁。双盲投稿里这是
  工程痕迹，建议裁掉（改 `fig2` 裁剪参数即可）。
"""

def main():
    text = DOC.read_text(encoding="utf-8")
    if HEAD in text:
        print("already appended, skip")
        return
    with DOC.open("a", encoding="utf-8") as f:
        f.write("\n\n" + BODY)
    print("appended, size =", os.path.getsize(DOC))

if __name__ == "__main__":
    main()
