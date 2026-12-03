import io
import os

P = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\RESULT.md"
MARKER = "## 术语与符号一致性（2026-11-17）"

SEC = MARKER + """

**扫描基线**

- `\\\\textsc{}` 共 18 处，全部属于 clear / blocked / undecidable 三种，无第四种、无大小写漂移、无 `\\\\textsc{Clear}` 之类的混写。
- 未包裹的裸 verdict 词仅 1 处：L51「two report clear passage」，此处 clear 是普通形容词（``畅通的通道''），不是三值 verdict，不标记是正确的。
- criterion / criteria 共 41 处，单复数全部与语义一致（单数指一个判据，复数指三个）。
- 三类判据的命名自洽：行文用 $P$ (perception) / $G$ (geometry) / $C$ (contact)，三个子节标题为「A. Perception voxels ($P$)」「B. Static-asset geometry ($G$)」「C. Contact ($C$)」。
- clearance 出现 25 次、gap 出现 5 次；gap 全部用于「the same gap」指同一个净空差值，不是另一个量，未混用。

**修 2 处**

1. **缺逗号导致主语误读**（§II-A 首句）：原为 ``For a planned segment $P$ samples points along it''，读起来像「segment 名叫 P」，而 $P$ 是判据名。改为 ``For a planned segment, $P$ samples points along it''。

2. **摘要与正文的判据行为冲突**：摘要原写 ``the voxel criterion reports nothing''，但正文明确「Zero occupied voxels therefore yields \\textsc{clear} or \\textsc{undecidable}, never \\textsc{blocked}」——既然会返回 undecidable，就不是「什么也没报」。审稿人会就此处追问。改为 ``the voxel criterion can return only \\textsc{undecidable}''，既与三值体系对齐，也让后文「silence is read downstream as permission」有了精确的指代对象。

**编译**：6 页，192,721 B；P1 目检确认摘要未溢出栏宽、Introduction 起始位置未移动；P2 目检确认逗号后句子主干清晰。
"""

if os.path.exists(P) and MARKER in io.open(P, encoding="utf-8").read():
    print("already appended, skip")
else:
    with io.open(P, "a", encoding="utf-8") as f:
        f.write("\n\n" + SEC)
    print("appended, size =", os.path.getsize(P))
