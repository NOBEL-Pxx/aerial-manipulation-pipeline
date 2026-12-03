import pathlib

DOC = pathlib.Path(r"C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat\Unity授权与双窗验收_2026-11-13.md")
block = """
### 9.80 Unity 渲染图入正文（2026-11-18）

<!-- DOC_UNITYFIG_20261118 -->

`§IV-G` 那句"同一 GLB 资产、不同代码库、不同图形栈、都不含屏障"此前只有文字。补一张第三方渲染器的画面，这句话就从断言变成可核对的事实，同时也是 Proposition 2 的第三个实例。

**素材**：`_unity_try_a.png`（1254×572），此前已去掉中文 ImGui 遥测 HUD，只剩建筑、路灯、树与投影。裁 `[0:412, 34:1254]` 去掉底部空地面，左下压深色半透明 "Unity" 标签。

**体积坑**：最初输出 `fig6_unity.pdf`，1220×412 的 RGB 位图被无损嵌入（Flate 对照片几乎不压缩），PDF 从 547 KB 涨到 1.55 MB。改存 JPEG（`dpi=300, quality=88`），`xdvipdfmx` 保留 DCT 流，图 106 KB，PDF 只涨 107 KB，终值 653,789 B。

**编号连带变化**：浮动体编号按源文件顺序，Unity 图在 §IV-G、净空曲线在 §V，所以 Unity 成为 **Fig.3**，净空曲线顺延 **Fig.4**。全文 6 处图引用全走 `\\ref`，无硬编码图号，`_audit_refs.py` 报 `label never referenced: none`。

**落页**：`[t]` + `\\columnwidth` 落 **P5 右栏**（Table III 之下、§IV-G 之上），与引用同页；净空曲线仍在 **P6 顶部**，与 §V-A 引用同页。

**caption**：`The same GLB mesh under a third renderer. The injected box exists in the physics world only: it appears in neither G, nor the second engine, nor this one. Three independent representations agree on a scene that is missing the obstacle.` 用 "representations" 不用 "renderings"——G 是几何资产不是渲染，三者共同的性质是"都是表示"。

**复核**：7 页，P7 左栏 §VI-B 剩余 + Threats + Outlook + refs [1]–[4]，右栏 refs [5]–[16]，版面平衡无空白页。

最终 **7 页 / 653,789 B**。
"""

DOC.write_text(DOC.read_text(encoding="utf-8").rstrip() + "\n" + block, encoding="utf-8")
print("doc new size:", DOC.stat().st_size)
