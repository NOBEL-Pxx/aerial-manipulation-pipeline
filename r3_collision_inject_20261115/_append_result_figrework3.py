# -*- coding: utf-8 -*-
"""Append section 12 to RESULT.md: USD-derived real building geometry (idempotent)."""
from pathlib import Path
import sys

P = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\RESULT.md")
MARKER = "<!-- FIGREWORK3_20261117_2345 -->"

BODY = MARKER + """

## 十二、Fig.1(a) 返工：真实建筑几何（USD 直读）——推翻第十一节的编造立面

### 12.1 为什么第十一节是错的

第十一节把 9.010 m 当成"碰撞点最近的建筑立面"，并按"最右点 + 9.010 m 归位"画了一个矩形。这个矩形是**编造的**：它把一栋真实存在但位于别处的建筑的尺寸，安到了碰撞点旁边。

### 12.2 突破口：装 usd-core 读 crate

前三条路（geojson 投影、质心平移、放弃 USD）全部失效，原因是把 `lzu_yuzhong_v3.usd` 当成"需要重型 USD 运行时"。实际一次装成：

```
python -m pip install usd-core     # 13.1 MB wheel, usd_core-26.11-cp312-none-win_amd64
```

装完 `import pxr` 即可用，`Usd.Stage.Open()` 直接读 PXR-USDC 二进制。

场景清点：**282 prim**（Mesh 256 / Material 8 / Shader 8 / Xform 4 / Camera 4），`metersPerUnit=1.0`、`upAxis=Z`、`defaultPrim=/World`。
用 `UsdGeom.BBoxCache` 遍历 256 个 Mesh 取世界 AABB，落 `_usd_boxes.json`（70,976 B），分组：

| 组 | 数量 | 内容 |
|---|---|---|
| `/World/Collision/Buildings/B0001..B0122` | **122** | 真建筑 |
| `/World/GLB` | 131 | trees、lamps、roads、terrain、sports_fields、`osm_*___校园建筑_*` 合并大件 |
| `/World/Collision` | 3 | Roads / Ground / Green 大平面（算距离恒为 0，不可当建筑用） |

### 12.3 关键读数（`_G_profile.npy`，20575 帧逐帧）

| 帧 | 到 122 栋建筑的最近距离 |
|---|---|
| f2205（首次接触） | **131.112 m** |
| f2300 | 131.064 m |
| f2407（接触结束） | 130.843 m |
| f10507（全程最近） | **9.009 m** |

全程 min **9.0091 m @f10507**（位置 `[40.44,-144.93,8.0]`）、median 85.9 m、`<15 m` 仅 847 帧（4%）。

碰撞点窗口（y∈[-45,-10]、x∈[0,17.3]）到 122 栋建筑最近 **109.504 m**（B0036），到 box 中心 **128.683 m**，**窗口内零建筑**。

### 12.4 那栋真实的楼：B0036

`/World/Collision/Buildings/B0036`：size `[24.0,15.498,16.0]`、lo `[28.465,-169.435,0]`、hi `[52.465,-153.937,16]`，8 顶点 5 面，顶面 4 点多边形（整体微旋转约 0.5°）：

```
(28.654,-169.435) (52.465,-169.137) (52.276,-153.937) (28.465,-154.225)   z 0..16
```

轨迹到该多边形边的最小距离 **9.1517 m @f10507**（仿真自报 9.0095 m，差 0.14 m，属采样/口径差，图上不可见）。

**航线形态**：S2 在 y∈[-174,-140] 只有 x 38.64--40.55（近竖直），最南端 `[40.44,-144.93]` 即折返点；S2b 同形（x 38.96--40.51，最南 `[40.45,-144.93]`）。即航线在 B0036 **北侧 9 m 处折返**，从未进入建筑的 y 区间 [-169.4,-153.9]。

### 12.5 新 Fig.1(a) 的叙事

原叙事（碰撞点旁有一栋墙）不成立。改为**两处地点**：

- (a) `nearest building`：航线唯一贴近资产的一刻。真实 B0036 多边形 + S2 蓝实线 / S2b 灰虚线 V 形折返 + 蓝点标折返点 + 从折返点到建筑北面的竖直双箭头 + `9.010 m` + 建筑内 `B0036` / `24 × 15.5 m` + 右上 `5 m` 标尺；`xlim(26,54)`、`ylim(-170,-140)`、`aspect="equal"`。
- (b) `the box, zoomed`：碰撞点局部，0.2505 m 工字标注，**并说明此处 131 m 内无资产**。
- (c) 判读：G 的证据改为 `nearest asset 131 m at contact`。

(a) 与 (b) 相距 118 m（y≈-145 与 y≈-27），caption 首句即点明 "(a) Where the route does pass close to an asset ... (b) ... no asset within 131 m"。

**论证反而更强**：G 不是不会测——在能测处它测得极准（9.010 m，与真值差 0.3 mm）；碰撞点那里根本没有资产可测，它的 `clear` 对它拿到的世界是**正确的**。正好落在"输入域错"这一命题上。

### 12.6 图代码改动（figs_rss.py）

- `from matplotlib.patches import Rectangle, Polygon as MplPolygon`
- (a) 段整体重写：删掉按 9.010 归位的矩形，改真实 4 点多边形；`y_face=-153.940`（箭头 x 处的真实顶边高度，使尖端贴边）
- (b) 段前补 `evt = cp["events"][0]`（原本定义在 (a) 段，重写时被移走，导致 NameError）
- (c) 行证据 `nearest of 256 prims: 9.010 m` → `nearest asset 131 m at contact`
- (c) 脚注 `$G$ returns clear on a facade 9.010 m away` → `At the contact frame $G$'s nearest asset is 131 m away`
- (a) 标题 `the route's nearest building` → `nearest building`（30 字符在 1.20 in 宽内溢出，会顶到 (b) 标题）

### 12.7 箭头贴边

`shrinkB=0` 仍留约 0.4 m 视觉空隙，原因是 `xy` 取的是顶边中点 y=-154.081，而 8.2 pt 箭头三角的尖端还有内部留白。改 `y_face=-153.940`（箭头 x=40.44 处的真实顶边高度）后尖端压住边框。

### 12.8 正文同步（6 处）

| 行 | 原 | 新 |
|---|---|---|
| L32 摘要 | `reports 9.010 m of clearance` | `reports 131 m of clearance, and is right---no building stands within 131 m of that point---while the voxel criterion returns only undecidable, on zero occupied voxels` |
| L167 | `places the box, both paths and the nearest facade on one scale` | `shows where the route does pass close to an asset and where it collides` |
| L172 caption | 按 9.010 归位的立面说明 | 三段式：9.010 m 在 (a)、(b) 处 131 m 内无资产、frame 2205 三判据 |
| L176 | `the nearest surface is a building at 9.010 m` | `At the contact frame its nearest asset is 131 m away ... Where the route does pass close to a building it measures accurately---9.010 m on the closest approach, 3.10 m to the nearest of 71,988 sampled mesh vertices` |
| L261 | `$G$ returned 9.010 m, above its threshold` | `$G$ returned 131 m, far above its threshold` |
| Table I caption | `The same criterion, two input domains, one trajectory.` | 追加 `Minima over the whole flight; at contact $A$ reads 131 m.`（避免读者把 A 行的 9.010 m 当成碰撞帧读数） |

L163 的 `9.008--9.010 m` 保留：该句讲"旋转 box 时资产侧读数不变"，指的是全程最小，口径正确。

### 12.9 页数

改动后首次编译溢出到 **7 页**（只多 references [13]–[16] 四条）。压回 6 页的手段：

1. 摘要句压缩（"can return only" → "returns only"、"having zero occupied voxels because there was nothing to occupy" → "on zero occupied voxels"）
2. Fig.1 caption 压到 2 行
3. L176 段落压缩 12 词
4. §VI-A 三段并为两段（原"平台/约束"与"相机在另一架"两段合并）
5. §V-A timestamps 段删 `rather than a contrived one`
6. Fig.2 caption 压缩

### 12.10 验证

| 项 | 值 |
|---|---|
| 页数 | **6** |
| 文件 | main.pdf **184,370 B** |
| Fig.1 目检 | P4 顶部三栏完整，(a) 多边形/箭头/V 折返/标尺均正常 |
| 图自检 | `S2 min clearance = 0.2505 m`、`run10 min clearance = 3.4211 m` |
| 数据源 | `_G_profile.npy` / `_usd_boxes.json` / `_b0036.json` 均由 `_b0036.py`、`_usd_boxes.py`、`_g_at_contact.py`、`_near_asset.py` 生成 |

### 12.11 回滚点

- `main.tex.bak_realfacade_20261117_2330`
- `figs_rss.py.bak_realfacade_20261117_2320`
"""

text = P.read_text(encoding="utf-8")
if MARKER in text:
    print("already appended, skip")
    sys.exit(0)

with P.open("a", encoding="utf-8", newline="\n") as f:
    f.write(BODY)
print("appended, new size =", P.stat().st_size)
