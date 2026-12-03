import io, os
P = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\RESULT.md"
TEXT = """

---

## 2026-11-16 · 补充实验、严格证明与插图修订

### 一、先修正一条上一轮的判断

上一轮提出"正向对照（障碍进资产 → G 报警 → 系统停）"作为最缺的实验，读代码后该端到端版本在本架构下不成立：`campus_inspection.py` 的在线 gate 是 `segment_gate(coverage, clearance)`，`clearance` 来自 `predict_segment()` 对**体素 memory**的采样，资产几何 G 只出现在事后 summary（第 498–506 行，且用硬编码半宽）。G 不是控制判据，把它接进决策环属于新增功能而非对照实验，故不做。

### 二、新增几何控制实验（collision_S2_small）

同一站位、同一静态条件，把障碍从 5×5×8 缩到 2×2×4（`WM_BARRIER_SCALE` 参数化）：

| 量 | 5×5×8（S2） | 2×2×4（S2_small） |
|---|---|---|
| 最小中心净空 | 0.2502 m | 0.8068 m |
| 接触事件 | 200 | 0 |
| 峰值力 | 133.708 N | 0 |
| occupied / known_free 体素 | 0 / 0 | 0 / 0 |
| gate_counts | 全 0 | 全 0 |
| passed | false | false |

结论：缩小后不再接触，净空从 0.25 升到 0.81 m，**判据的判定一项没变**——零观测、零 gate、同样在资产上通过。净空 0.81 m 仍低于 1.0 m 验收线，于是任务第二次"不达标却无人报警"。这比"再多跑几个位置"更有价值：它证明判据的输出与物理结果解耦，判定跟踪的是资产，不是结局（写入 Limitations 第 1 条）。

证据文件：`collision_S2_small\\geometry_control.json`、`summary.json`、`contact_probe.json`、`flight.npy`。

### 三、理论：两处 Rationale 改为严格证明

第 97 行、第 101 行原为 `Rationale`（一句话论证，易被判同义反复），现改为带 $\\square$ 的 `Proof`，各控制在 2 行以不增页：

- 命题 1 证明：G 返回 $\\phi(\\min_{p\\in\\mathcal{M}_G} d(\\mathbf{x},p))$，$\\phi$ 单调；缺失 $o$ 的集合对 $o$ 的任何内容给出同一最小值；细化只增元素、不能增源里从未有的东西。
- 命题 2 证明：P 只依赖 $\\mathcal{M}_P$，两条诱导同一体素的轨迹得到同一判定，其中一条正是即将飞的那条——这是复读控制器输入，不是独立见证。

### 四、理论：coverage 第一次有形式定义

正文此前五次使用 coverage 却无定义。现写入原则 4：

$$\\mathrm{cov}(S)=\\frac{|\\mathcal{O}\\cap S|+|\\mathcal{F}\\cap S|}{|S|}$$

放在原则 4 而非 §II-A，是为了不增加行数（§II-A 加一句会把第 6 页顶出去）。

### 五、插图：把"沉默"画出来

Fig.4(a) 新增 $M_{\\min}$ 以下的浅灰带，并标注 *no verdict issued here*。此前曲线在 0.25 m 处看起来是个确定的测量值，读者无法知道那段没有数据；加带之后，轨迹穿行于危险区而**没有任何判定标记**这件事变成可见的。

Fig.4(b) 原有两处注释（红 peak、蓝 contact 区间）在 2200–2400 帧重叠，合并为一条两行注释：`2205–2407: gap 0.28–0.39 m / peak 133.7 N, 200 events`，深灰统一配色。

### 六、版本与页数

- `main.pdf`：**992.09 KiB / 6 页 / 13 条参考文献**，无 undefined 引用。
- 为容纳上述内容，压掉约 28 词：§V-A 第三段、§V-B 第二段、§III-A、§III-D、§IV-C 第二段、§IV-D 第二段、§VI-C 展望、Fig.4 图注。
- 代码改动 `campus_inspection.py` 已备份为 `.bak_barrierparam_20261116_034506`（27,821 B）。
- 新增环境变量 `WM_BARRIER_SCALE`（默认 "5,5,8"）、`WM_BARRIER_SIDE`（默认 0），summary 的半宽也改为读同一变量。

### 七、未做，及原因

1. **端到端正向对照**：架构上不成立（见第一节）。
2. **多位置扫描**：`WM_SEED` 只能产生 ±0.30 m 目标抖动，与障碍位置无关；扩大抖动会让巡检目标跑偏。沿航线改距离需要另设变量，但结论是 Proposition 1 的直接推论，实验重复的边际价值低。
3. **误报率**：需多条不同航线，本轮未跑；文中 Limitations 第 2 条与 Table II 均已声明。
4. **Fig.5（S2b 体素覆盖度 + gate 决策点）**：数据现成（164 occupied / 1330 known_free，4 个决策点），但六页装不下，留作 Stage 2。
5. **Fig.3 标注起飞点 blocked 决策**：Fig.3 的 ylim 为 $[-46,-16]$，起飞点在 $y\\approx -0.06$，落在视窗外；扩视野会压扁擦碰细节，故不标。

### 八、一项未验证，必须写明

改 `campus_inspection.py` 后，**没有重跑默认参数**去验证 flight.npy 的 sha 是否仍为 `2bea05d5`。依据是代码路径分析：`BARRIER_SIDE=0` 时 `if BARRIER_SIDE:` 分支不进入，`SetScale` 与半宽数组解析为同一数值，故默认行为应与改动前逐字节相同。这是推理，不是实测。若要把这条从"推理"升为"实测"，需在 `WM_STATIC=1` 下跑一次默认参数并与 `collision_S2_static\\flight.npy` 比对 sha256。
"""
with io.open(P, "a", encoding="utf-8") as f:
    f.write(TEXT)
print("appended", os.path.getsize(P), "bytes")
