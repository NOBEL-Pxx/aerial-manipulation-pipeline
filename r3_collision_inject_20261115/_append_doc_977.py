from pathlib import Path

P = Path(r"C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat\Unity授权与双窗验收_2026-11-13.md")
MARKER = "<!-- DOC_FIG1B_TRUNC_20261117 -->"

BODY = """
**Fig.1(b) 的 box 截断标记（2026-11-17）**

Fig.1(b) 里粉色 box 块从左边框和底边框溢出，看起来像绘图事故。根因不是线宽，是几何：`Rectangle` 从 `(CENTER-HALF) = (5.029, -29.469)` 画起，而视图只到 `x=6.5, y=-28.6`，块被 clip 到轴边，贴着 spine 就显成外溢。

改成显式截断：块只画到 `x=6.35`、`y=-28.35`，被截的左边与底边换成红色虚线，另加 `box` 标注。`xlim` 收到 6.2、`ylim` 放到 -28.9，顺手把 x/y 范围配成精确 1:1。`0.2505 m` 标注从 `(7.5, -25.55)` 右移到 `(8.25, -25.35)`——块左边界收进来之后，原位置会让文字被左侧虚线压住。

自检值不变（0.2505 / 3.4211），只动版式。图 150,819 → 154,486 B、47,209 → 47,300 B。编译 **7 页 / 184,182 B**，回读 P4、P6 均无溢出。

最终 **7 页 / 184,182 B**。
"""

s = P.read_text(encoding="utf-8")
if MARKER in s:
    print("already applied")
else:
    P.write_text(s.rstrip() + "\n\n" + MARKER + BODY, encoding="utf-8")
    print("appended ok")
