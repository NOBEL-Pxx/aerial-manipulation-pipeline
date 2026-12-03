import io
import os

P = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\RESULT.md"
MARKER = "## 投稿前一致性校对：数字与交叉引用（2026-11-17）"

SEC = MARKER + """

**机械检查（全部通过）**

- `\\\\label` 7 个，全部至少被 `\\\\ref` 引用一次；无 `\\\\ref` 指向不存在的 label（反向亦无）。
- `\\\\bibitem` 16 条；`\\\\cite` 17 处、16 个 unique 键，与 bibitem 一一对应，无未定义引用、无孤立条目。
- 正文 116 个不同数值 token 已定位到行号（`_audit_consistency.py`）。

**修正 1：`0.251` → `0.2505`（Abstract、Table I、§IV-C 共 3 处）**

原表述为 `A^+ = 0.251 m`、`Internal = 0.2502 m`、末行差 `0.0003 m`，但 0.251 − 0.2502 = 0.0008，与 0.0003 不等，属算术可被一眼抓破的自相矛盾。精确口径：

| 量 | 值 | 来源 |
|---|---|---|
| A+（指令轨迹上的几何最小净空） | 0.2505227508544934 @f1974 | `threshold_sensitivity.json → s2_min_clearance_m` |
| Internal（实测机体最小中心距） | 0.25018671545652893 | `collision_S2_static/summary.json → obstacle_min_center_clearance_m` |
| 差 | 0.000336 → 0.0003 | 计算 |

改后 0.2505 − 0.2502 = 0.0003，与表内差值和正文 `0.3 mm` 完全自洽。§IV-A 的 `0.2510 m`（f2205 实测机体）保持不变：它与 0.2505 分属不同帧、不同轨迹。

**修正 2：`25.7 m` → `28 m`（§VI-A）**

`25.7\\\\,m approach` 全文仅此一处，在 `collision_halt_*`、`sweep_out`、`collision_S2*` 及整个仓库中均无数据源（大目录 grep 命中的 25.7 全部为 VLA 日志时间戳与无关坐标）。已改用正文反复出现的 28.0 m 沿路注入距离（Abstract L32「28 m ahead」、§III「centred 28.0 m along the route」），语义不变（接近段长度装不进 2×2 m 房间）。

**判定自洽、保留不动**

- `0.25–0.28 m`（L157，202 帧实测机体）、`0.28–0.39 m`（L246，指令轨迹，句中有「as plotted from the commanded state」限定）、`0.25–0.39 m`（Fig.2 caption，两者并集且已用「the body some 3 cm inside its commanded position」解释 0.28−0.25=0.03）。
- `0.25` 与 `0.250` 的写法差异是有意的：前者为描述性读数，后者用于「复现同一 gap」的精确断言（0.250 m 出现在 §IV-B、§V-B、§VI-C）。
- `0.048 m` 巡检误差与 `summary.json → inspection_error_m = 0.0482` 吻合。

**编译验证**

6 页，192,221 B（+22 B）；内嵌字体结构未变（Type3=0、TrueType=8、Type1C=17）；P1/P3/P5/P6 逐页目检：Abstract 与 Table I 显示 0.2505，§VI-A 显示 28 m，表格不溢出，参考文献 [1]–[16] 完整收尾。

**备份**：`main.tex.bak_consistency_20261117_010448`（修正前快照）。
"""

if os.path.exists(P) and MARKER in io.open(P, encoding="utf-8").read():
    print("already appended, skip")
else:
    with io.open(P, "a", encoding="utf-8") as f:
        f.write("\n\n" + SEC)
    print("appended, size =", os.path.getsize(P))
