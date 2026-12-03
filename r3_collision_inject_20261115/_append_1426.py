import io, os, json, pathlib

RES = pathlib.Path("RESULT.md")
block = """
## 14.26 补 run 落地：判决池 43→38，阈值两侧 19/19 零例外，Fig.3 拉回第 6 页

<!-- GATE_POOL_38_20261118 -->

### 14.26.1 第二批 facade 感知跑批的结局

`sweep_facade_sense2.py`（4 个 run，k4–k7）全部跑完，进度文件终态 `ALL DONE`。

| run | rc | summary | gate 判决 | 处置 |
|---|---|---|---|---|
| s_k4 | 3221226505 (0xC0000005) | False | 无 | Isaac Sim 启动期 OOM（`LLVM ERROR: out of memory` / `carb.tasking.plugin ... bad allocation`，位置 `_wait_for_viewport` 与 `teleop_m1.py:295`）。不是 facade 4 不可达——起跑时机器并存 5 个 python 进程、合计约 19 GB，RAM 63.7 GB 只剩 21.0 GB 空闲 |
| s_k5 | 0 | True | 5 条 | 采用 |
| s_k6 | 0 | True | 5 条 | 采用 |
| s_k7 | 0 | True | 5 条 | **与 s_k6 逐字段完全相同**，作重复 run 剔除 |

`s_k7` 与 `s_k6` 的 goal 均为 `[40.47, -178.44, 8.0]`，`occupied_voxels=300`、`known_free_voxels=1686`、`events=14` 全同，5 条 gate 的
`coverage / gate / segment` 也逐一相同——`WM_GOAL_K` 递增时第 6 与第 7 近的 facade 解析到同一面，是同一场景的重复 run。

### 14.26.2 判决池从 43 收到 38

按 run 批次去重（k7 整批剔除，run 内部的重复评估保留，因为它们是不同的 gate 事件），得到：

| run | 判决数 | clear | blocked | undecidable |
|---|---|---|---|---|
| k0（= S2b） | 7 | 3 | 1 | 3 |
| k1 | 7 | 3 | 0 | 4 |
| k2 | 11 | 5 | 1 | 5 |
| k3 | 3 | 1 | 0 | 2 |
| k5 | 5 | 2 | 0 | 3 |
| k6 | 5 | 2 | 1 | 2 |
| **合计** | **38** | **16** | **3** | **19** |

阈值两侧的分置是**完全对称**的：

- `coverage < 0.40`：**19 条，19 条全 `undecidable`**，零例外；
- `coverage >= 0.40`：**19 条，19 条全是确定判决**——16 `clear` + 3 `blocked`，零例外。

新增的 10 条判决（k5 的 5 + k6 的 5）没有一条破坏这个分界；最高 coverage 从 0.5641 变成 0.5641（k5 的 0.4487 / 0.4359、k6 的 0.5128 都落在既有区间内，k6 的 0.4872 判为 `blocked` 与 k0 的 0.4487、k2 的 0.4103 同属"在阈值右侧但被屏障判阻断"的一类）。

### 14.26.3 实测复核（不是估计）

```
k0: 7 total  3/1/3
k1: 7 total  3/0/4
k2: 11 total  5/1/5
k3: 3 total  1/0/2
k4 missing
k5: 5 total  2/0/3
k6: 5 total  2/1/2
k7: 5 total  2/1/2
raw total: 43  [18, 4, 21]
```

k7 整批剔除后 38 条 `[16, 3, 19]`。画图脚本自检打印：

```
gate points: 38  below 0.40: 19 (19 undecidable)  above: 19 (16 clear / 3 blocked)
```

`sweep_s_*` 各面的障碍最小间隙（`obstacle_min_center_clearance_m`）：k1 4.4245、k2 4.6488、k3 2.2633、k5 3.3013、k6 3.8976——并集仍是 **2.26–4.65 m**，正文那句 clearance 范围不需要改。

### 14.26.4 绘图改动

`figs_rss.py` 的 `fig_timeline` 判决池循环由 `for k in (1, 2, 3)` 改为 `range(1, 8)`，并只做**批次级**去重：

```python
batches = {("s2b",): gates}
for k in range(1, 8):
    p = ROOT / f"sweep_s_k{k}" / "summary.json"
    if p.exists():
        batches[k] = [...]
seen_arith, gates = set(), []
for k, bt in batches.items():
    fp = tuple((round(e["coverage"], 4), e["gate"], e["segment"]) for e in bt)
    if fp in seen_arith:
        continue
    seen_arith.add(fp)
    gates += bt
```

不走逐条去重，是因为 `s_k5` 内部就有两条 `(0.3974, undecidable, 473)`——它们是同一次飞行里两次独立的 gate 事件，不是重复记录，逐条去重会误删真实判决并把总数压到 33。

新版图：`fig4_clearance_timeline.png` 168,141 B、`.pdf` 46,064 B，38 点。

### 14.26.5 版面：Fig.3 从第 7 页拉到第 6 页

此前 Fig.3 落在 P7 顶部而正文引用在 P6。试了两件事，第二件成功：

1. 把两个段落压短（§V-B 一段 7 行→4 行、§VI-A 一段 4 行→3 行）——**无效**，图仍在 P7；
2. 把整个 `figure*[t]` 块**从 §V-B 引用处前移到 §IV-G 末尾（`\\section{Why the Criteria Fail Together}` 之前）**——**成功**，图落到 P6 顶部，与引用它的 "Fig. 3 plots the consequence..." 同一页。

跨栏浮动体的落点由它在源文件里的位置决定，不在引用位置；往前放一个章节就足以换页，不需要删正文。

### 14.26.6 口径同步（五处）

| 位置 | 改动 |
|---|---|
| Fig.3 caption (c) | `below C_min=0.40 all 15... above it all 18... 15 CLEAR and 3 BLOCKED` → **`all 19 ... all 19 ... 16 CLEAR and 3 BLOCKED`** |
| §V-A Panel(c) 三句 | `the fifteen decisions ... the eighteen ... fifteen CLEAR, three BLOCKED` → **`the nineteen ... the nineteen ... sixteen CLEAR, three BLOCKED`** |
| §V-A 同句开头 | `across the seven sensing runs` → **`across the six sensing runs`**（k4 崩溃、k7 与 k6 重复，可用独特 run 只有 6 个） |
| §V-B | `fifteen of the thirty-three` → **`nineteen of the thirty-eight`** |
| §VI-B 2) | `12 CLEAR, 2 BLOCKED and 14 UNDECIDABLE over 28 gate decisions (3/1/3, 3/0/4, 5/1/5 and 1/0/2)` → **`16 CLEAR, 3 BLOCKED and 19 UNDECIDABLE over 38 gate decisions (3/1/3, 3/0/4, 5/1/5, 1/0/2, 2/0/3 and 2/1/2)`**；同句 `four corridors` → **`six corridors`**；小节标题 `Four corridors, one box.` → **`Six corridors, one box.`** |

`six sensing runs` 在源文件里出现 2 次（caption 与 §V-A 正文），一次全局替换完成，核对无误。

### 14.26.7 编译与自检

```
note: Writing `main.pdf` (534.04 KiB)
PDF = 547011 B
pages: 7
bibitem never cited: none
label never referenced: none
numbered blocks: []
```

`_check_submission.py` 只剩两条固有提示：`http://www.ams.org`（amsmath/amssymb 宏包内嵌的字体 URL，非泄漏）与 tabular 的 `@{}` 列格式。`/Author` 为 absent，`Draft` / preprint / 机构名 / 地名全部 absent。

字号、版心、页数均未变，仍是 7 页。

**最终 7 页 / 547,011 B。**
"""

s = RES.read_text(encoding="utf-8")
RES.write_text(s.rstrip() + "\n" + block, encoding="utf-8")
print("RESULT.md new size:", RES.stat().st_size)
