import pathlib

RES = pathlib.Path("RESULT.md")
block = """
## 14.27 Unity 渲染图入正文（Fig.3），GBL 第三个渲染方

<!-- UNITY_FIG_20261118 -->

### 14.27.1 为什么这张图值得进正文

§IV-G 已经陈述了"同一 GLB 资产、两个引擎、都不含屏障"，但这句话此前只有文字，没有图。审稿人无法从文字判断"第二个引擎也不含屏障"是不是一句自我声明。把第三方渲染器的画面放进正文，这句话就从断言变成可核对的事实——并且它同时是 Proposition 2 的第三个实例：读的是表示，不是世界。

素材：`results/r3_campus_switch/_unity_try_a.png`（1254×572，744,543 B），此前已去掉左下角的中文 ImGui 遥测 HUD，只剩建筑、路灯、树与投影。

### 14.27.2 生成方式与尺寸控制

`figs_rss.py` 新增 `fig_unity()`：

```python
fig = plt.figure(figsize=(3.44, 1.34))
ax = fig.add_axes([0.004, 0.004, 0.992, 0.986])
img = plt.imread(str(OUT / "_unity_try_a.png"))
ax.imshow(img[0:412, 34:1254], interpolation="lanczos", aspect="auto")
ax.text(0.022, 0.055, "Unity", transform=ax.transAxes, fontsize=7.4, ...
```

裁 `[0:412, 34:1254]` 去掉底部约三成空地面与左边缘，保留建筑主体；左下角压一个深色半透明底的 "Unity" 标签。

**输出格式踩过一个坑**：最初输出 `fig6_unity.pdf`，把 1220×412 的 RGB 位图无损嵌进 PDF（Flate 对照片类内容几乎不压缩），PDF 从 547 KB 直接涨到 **1.55 MB**。改成 matplotlib 直接存 JPEG（`dpi=300, pil_kwargs={"quality": 88}`），`xdvipdfmx` 对 JPEG 保留 DCT 流，图文件 106,144 B，PDF 只涨 107 KB，最终 **653,789 B**。

### 14.27.3 插入位置与编号变化

插在 §IV-G 第二段之后（`\\begin{figure}[t]`，`width=\\columnwidth`），并加一句正文引用：

> Fig.~\\ref{fig:unity} shows that same asset a third time, under a renderer with its own lighting model, and again without the barrier.

**编号连带变化**：浮动体编号按源文件出现顺序，Unity 图（§IV-G）在净空曲线（§V）之前，因此 Unity 成为 **Fig.3**，净空曲线顺延为 **Fig.4**。全文 6 处图引用全部走 `\\ref`，没有硬编码图号，`_audit_refs.py` 复核 `label never referenced: none`。

### 14.27.4 落页

`[t]` + `\\columnwidth` 落在 **P5 右栏**，位置在 Table III 之下、正文引用它的 §IV-G 段落之上——图与引用同页，不需要翻页。净空曲线（Fig.4）仍在 **P6 顶部**，与 §V-A 的引用同页。

### 14.27.5 caption

> The same GLB mesh under a third renderer. The injected box exists in the physics world only: it appears in neither $G$, nor the second engine, nor this one. Three independent representations agree on a scene that is missing the obstacle.

措辞用 "representations" 而非 "renderings"：$G$ 是几何资产不是渲染，三者共同的性质是"都是表示"。

### 14.27.6 复核

```
note: Writing `main.pdf` (638.47 KiB)
PDF = 653789 B
pages: 7
bibitem never cited: none
label never referenced: none
numbered blocks: []
```

仍是 7 页（上限 8 页不含 refs）。P7 左栏为 §VI-B 剩余 + Threats + Outlook + refs [1]–[4]，右栏 refs [5]–[16]，版面平衡，无空白页。

**最终 7 页 / 653,789 B。**
"""

s = RES.read_text(encoding="utf-8")
RES.write_text(s.rstrip() + "\n" + block, encoding="utf-8")
print("RESULT.md new size:", RES.stat().st_size)
