from pathlib import Path

P = Path(r"C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat\Unity授权与双窗验收_2026-11-13.md")
MARKER = "<!-- DOC_NUMERIC_AUDIT_20261117 -->"

BODY = """
**数字自洽性总检（2026-11-17）**

扫全稿每个带单位数字并回数据核对，改八处，其中一处是真错、五处是叙述与数据不符。

**一处索引错位**：`flight.npy` 不从仿真第 0 帧开始记录。`collision_matrix.json` 记首次接触 `frame 2205, pos [8.763,-24.218,8.031]`，而 `flight.npy[1974]` 逐位等于该位置，故 **npy 索引 = 仿真帧号 − 231**。按此重算接触期（sim 2205–2407 = npy [1974,2176]，203 帧）：min **0.2505 @2205**、max **0.2817 @2377**、mean 0.2791。**最小值恰好落在首次接触帧**，所以 L172 的 0.25–0.28 是对的，错的是它的帧号与「231 frames later / 0.2510 m / under a millimetre」那段叙述；L254 的 0.28–0.39 和 L259 caption 的 0.25–0.39 才是要改的。

三处改写后：L172 换成「最近点与碰撞点是同一瞬间」加「机体半径 0.25 m、冲击瞬间几何间隙 0.5 mm 且为正，净空判据会把它读成近距擦过」；L254 改 `holds a 0.25--0.28 m band`；L259 改 0.25–0.28。论点由「两点距离极近」升级为「几何说没碰到、力传感器说碰到了」。

**五处叙述缺陷**：Table I 表头 `Frames in` 改 `Inside`；L168 的 `0.25 m` 改 `0.2505 m`；L174 补 `at four of five angles`（15 度那例 asset-side 是 131.67 m，不是 9.008–9.010）；L176 补 28 m（原列 4 档加 3 侧移只有 7 例，却称 seven of eight）；L178 的 `151` 改 `150`（实测 150.48）。

**全数复核通过**：旋转峰值 207.41 / 127.14 / 54.70 / 51.86 N 对上 51.9–207.4；侧移八例全 200 接触、+4.0 m 得 0.309；四 facade 0.2502 / 0.2499 / 0.2500 / 0.2499、spread 0.305 mm、全 200 接触；3.4207 m、164 体素、frame 2356 位置 `[9.302,-24.187,8.032]`、全飞行 max 119.40 m 均逐位吻合。

改后 7 页 / 184,102 B，回读 P3、P4 均无溢出。

最终 **7 页 / 184,102 B**。
"""

s = P.read_text(encoding="utf-8")
if MARKER in s:
    print("already applied")
else:
    P.write_text(s.rstrip() + "\n\n" + MARKER + BODY, encoding="utf-8")
    print("appended ok")
