import io

P = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\RESULT.md"

SEC = """

## 14.25 Fig.3(c) 由 7 点单 run 扩为 28 点四 run；Fig.2 加机载臂面板

<!-- FIG3C_28POINTS_20261118 -->

**发现一：`collision_S2b_sensing` 与 `sweep_s_k0` 是同一批 run。** 逐字段比对 7 次判决的 `coverage / gate / predicted / segment / position`，全部相同（`counts={clear:3, blocked:1, undecidable:3}`、`forced=4`）。因此全库可用的 gate 判决是 **28 次**，不是 35 次——把 S2b 与 k0 同时画入等于重复计点。原 (c) 面板只画 S2b 的 7 个点，正是这个混淆的后果。

**发现二：28 次判决在 $C_{\\min}=0.40$ 两侧完美分离。** coverage 分布 min 0.3205 / max 0.5641；`[0.30,0.35)=2`、`[0.35,0.40)=12`、`[0.40,0.45)=7`、`[0.45,0.50)=1`、`[0.50,0.55)=4`、`[0.55,0.60)=2`。**低于 0.40 的 14 次全为 undecidable；不低于 0.40 的 14 次全为确定判决（12 clear + 2 blocked），无例外。**

**面板重构**：横轴改 coverage（0.278–0.600），纵轴改三档 verdict（undecidable=0 / blocked=1 / clear=2）加 `np.random.default_rng(11).uniform(-0.16,0.16)` 抖动；0.40 处竖虚线 + `$C_{\\min}$` 标注；y 轴刻度 `["undecidable","blocked","clear"]`。**取消原图例**——y 轴标签已标明类别，省出的右侧空间留给散点。原「gate decision 序号 vs coverage」的折线关系被弃用：序号与 coverage 无因果关系，读者无法从序列号读出阈值。

**caption 与正文同步**：caption 第三句改为 `below C_min = 0.40 all 14 are UNDECIDABLE, above it all 14 are definite---12 CLEAR and 2 BLOCKED`；§V-A 净空曲线段末新增三句 `Panel (c) turns the same gate around ... Coverage does not shade a verdict; it decides whether there is one to shade.`

**§V-B 口径修正**：原句 `of seven gate decisions in the perception-on run three were exactly that` 只引用单 run，与新图的 28 次口径冲突，改为 `fourteen of the twenty-eight decisions fall`（命中率相同：14/28 = 50%，原 3/7 = 43%，属于同一量级但口径已统一到全库）。

**Fig.2 扩为三面板**：`(a) the vehicle`（示意 + $r_c$ 碰撞代理）、`(b) the imported scene`（Isaac 校园 B0036 among 256 boxes）、新增 `(c) the arm`（`campus/grasp_approach.png` 裁 `[0:560, 230:520]`，机载腹部相机视角的 SO-101 臂 + 红方块）。caption 补 `(c) The arm mounted below the airframe, seen from the belly camera in the grasp trials; it never enters the collision experiment.`——**显式声明该臂不参与碰撞实验**，避免与 §VI-A「real-robot 未做」自相矛盾。

**跑批尝试与失败记录**：`sweep_facade_sense2.py`（facade k4–k7，`WM_BARRIER=1`、`WM_STATIC=0`、timeout 1500 s）在 `s_k4` 上崩溃，rc=`3221226505`（0xC0000005 access violation），err log 显示 `LLVM ERROR: out of memory` / `carb.tasking.plugin ... bad allocation`，位置在 `isaacsim.simulation_app::_wait_for_viewport`。**属 Isaac Sim 启动期 OOM，不是 facade 不可达**；进程表显示当时并存 5 个 python（合计约 19 GB）。此批未产出新判决，28 点仍是全库全部证据。若需补 0.60 以上区间，应在单跑、冷启动条件下重试。

**复核**：7 页 / 545,282 B；9 labels / 13 refs / 16 cite keys 全闭合。

**最终 7 页 / 545,282 B。**
"""

with io.open(P, "a", encoding="utf-8") as f:
    f.write(SEC)
print("appended", len(SEC), "chars")
print("new size:", __import__("os").path.getsize(P))
