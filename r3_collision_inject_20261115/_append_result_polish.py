import io
import os

P = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\RESULT.md"
MARKER = "## 语言润色（2026-11-17）"

SEC = MARKER + """

通读全文 289 行源码，逐句过一遍，找出 5 处需要改的；余下的句子判定不动。

**修的 5 处**

1. **L64 缺介词，句子无主语**：「Closest is certifiably-correct mapping」读不通（closest 后面少了 to this）。改为「Closest to this is certifiably-correct mapping」。
2. **L107 符号歧义**：「$P$1-silent」渲染成「P1-silent」，读者会当成 $P_1$（perception 的下标形式），而 $P$ 是判据符号。改为「Prop.~1-silent」，明确指向 Proposition 1。
3. **L115 缺量纲**：「flying a pre-planned 318 m route at 8.0 m」——8.0 m 是高度还是间距无法判断（318 m 已经是路线长度，两个 m 并置更容易误读）。补「altitude」。
4. **L159 缺冠词**：「Barrier at 16, 20, 24 and 34 m along the route ... reproduces」读成电报体省略，且主语与谓语数不一致。补「A barrier at ...」，谓语 reproduces 才对得上。
5. **L178 与刚改的摘要冲突**：「so there is no verdict to give」——按 §II-A 的定义，O 与 F 同时为空时返回的是 undecidable，不是「无判决」。与摘要「can return only \\textsc{undecidable}」直接矛盾。改为「the only verdict available is \\textsc{undecidable}」。

**判定不动 3 处**

- **seven vs twelve 不矛盾**：L228 的「Seven independent launches」是同一配置重复启动 7 次验证 bit 一致；L292 的「twelve runs across eight placements and four corridors」是 8+4=12 次不同几何。两者统计对象不同，算术自洽，不需调和。
- **L224「Two facts follow」**：后面接的是两条 fact 加一句 qualification（θ 低于机体半径永久沉默），第三点属限定而非第三条 fact，措辞可接受。
- **L37 破折号并列**：三个并列项中第一项（planners guaranteeing...）无「fast enough」，与后两项结构略不齐；但这是刻意的节奏差（先给动作、再给速度），改齐反而变滞，不动。

**编译**：6 页，192,750 B；P2 目检确认「Closest to this」「Prop. 1-silent」「8.0 m altitude」三处渲染正常；P3 目检确认「A barrier at ...」「the only verdict available is \\textsc{undecidable}」；P4 目检 Fig.1、Table II、§IV-D–G、§V-A 未受影响。
"""

if os.path.exists(P) and MARKER in io.open(P, encoding="utf-8").read():
    print("already appended, skip")
else:
    with io.open(P, "a", encoding="utf-8") as f:
        f.write("\n\n" + SEC)
    print("appended, size =", os.path.getsize(P))
