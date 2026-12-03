import io

P = r"C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat\Unity授权与双窗验收_2026-11-13.md"

SEC = """

## 9.78 Fig.3(c) 扩到 28 次判决，Fig.2 补机载臂

<!-- DOC_GATE28_20261118 -->

**先说一个查出来的混淆**：`collision_S2b_sensing` 和 `sweep_s_k0` 是同一批 run，7 次判决的 coverage、gate、predicted、segment、position 逐字段一致。所以库里能用的判决是 **28 次**（k0 的 7 + k1 的 7 + k2 的 11 + k3 的 3），不是 35 次。原来 Fig.3(c) 只画 S2b 的 7 个点，就是这个混淆造成的。

**28 个点在 0.40 两侧完全分开**：coverage 从 0.3205 到 0.5641，`< 0.40` 的 14 次全部 undecidable，`>= 0.40` 的 14 次全部是确定判决（12 clear + 2 blocked）。没有例外的点——这比原来 7 个点的折线图强得多，阈值不再是「大致在这个位置」，而是「两侧零重叠」。

**面板改成散点**：横轴 coverage（0.278–0.600），纵轴三档 verdict 加抖动，0.40 处竖虚线标 $C_{\\min}$，y 轴刻度直接写 undecidable / blocked / clear。**原图例删掉**——y 轴标签已经标明类别，腾出的右侧空间给散点用。原来那个「第几次判决 vs coverage」的折线关系也弃用：序号和 coverage 没有因果关系，读者没法从序号读出阈值。

**正文补了一句**（§V-A 净空曲线段末）：`Panel (c) turns the same gate around ... Coverage does not shade a verdict; it decides whether there is one to shade.` 同时 §V-B 里原来「七个判决里三个是 undecidable」的单 run 口径，改成 `fourteen of the twenty-eight`，与新图一致。

**Fig.2 从两栏扩到三栏**：加了 `(c) the arm`，取 `campus/grasp_approach.png` 裁 `[0:560, 230:520]`，是在腹部相机视角下看到的 SO-101 臂和红方块。caption 里写明 **该臂不参与碰撞实验**，否则和 §VI-A「真机还没做」自相矛盾。

**想加 run 补 0.60 以上区间，失败了**：新写的 `sweep_facade_sense2.py` 跑 facade k4–k7，第一个 `s_k4` 就崩，rc=3221226505（access violation），日志里是 `LLVM ERROR: out of memory` 和 `carb.tasking.plugin ... bad allocation`，挂在 `isaacsim.simulation_app` 的 `_wait_for_viewport` 上。原因是 Isaac Sim 启动阶段内存不够——当时机器上并存 5 个 python 进程，合计约 19 GB。**不是 facade 4 不可达**。这批没产出任何新判决，28 点仍是全网证据。真要补 0.60 以上，得单跑、冷启动再试。

7 页 / 545,282 B，引用全闭合。

最终 **7 页 / 545,282 B**。
"""

with io.open(P, "a", encoding="utf-8") as f:
    f.write(SEC)
print("appended", len(SEC), "chars")
print("new size:", __import__("os").path.getsize(P))
