# 交接给 Codex：CausalPhi × 机载机械臂 融合课题（2026-11-06）

> 接上一份 `交接_CODEX_2026-11-05.md`（悬停调参/模式切换/校园验收仍归你）。
> 本文是**新增研究线**的交接：把课题组 CausalPhi（因果世界模型，CVPR）接到机载机械臂仿真上。
> 完整分析在 `research\aerial_manipulation_research_directions_2026-11-06.md`（§九、§十）。

## 1. 一句话背景

CausalPhi 是一个"线性因果世界模型"：观测 = 根因脉冲 E × (I−G)⁻¹ 多跳重传播，用闭式公式从观测恢复因果图 G，并做外科手术式反事实（定理 1-5 齐全）。
它的验证全靠视频（Physion + Wan2.2-5B 渲染），**没有物理地面真值**。
我们的整机仿真（臂→CoM→反作用→机体，可逐关节打脉冲）正好是它的"完美物理实例"：
**因果图有真值、干预是真 do-操作、反事实可对 PhysX 逐节点验证。**

## 2. 资源位置

| 资源 | 路径 |
|---|---|
| CausalPhi 代码（解压后） | `C:\Users\Administrator\Downloads\CausalPhi_CVPR\` |
| 五大模块源码 | `core\module1_gauge.py` / `module2_chrono_inspre.py` / `module3_wavefront.py` / `module4_repropagator.py` / `module5_manipulation.py` |
| 定理证明 | `C:\Users\Administrator\Downloads\理论证明.md`（定理 1-5 完整证明） |
| 方法论文档 | `C:\Users\Administrator\Downloads\NewMethod (1).md` |
| 评测 baseline 实现 | `tables\run_table1_discovery.py`（含 NOTEARS/PC/Cov/R_traj/vanilla-inspre） |
| 我方研究提案 | `research\aerial_manipulation_research_directions_2026-11-06.md` |

## 3. 已核实的关键事实（读源码后）

1. **core/ 五个模块是纯 PyTorch，与视频无关**：输入 `q [1,T,M,d]` 张量 → 输出 (G, V, U)。我们的状态序列可直接喂。
2. **他们当前的 step0-5 是干跑沙盒**：数据是代码内置合成特征（内置真值 G_true 多米诺链），真数据提取还没做。所以不存在"等他们真数据"的依赖。
3. **评测口径现成**：图恢复精度（F1/SHD）的 baseline 脚本直接可搬。
4. 我们系统的"槽位"= 28 维状态（6 关节 + 3 位 + 3 速 + 3 欧拉 + 3 角速 + 3 CoM + 3 力矩 + 4 桨），d 可设 1（标量通道）。

## 4. 你需要做的三件事（按顺序，都在你熟悉的仿真管线上）

### E1（先做，一周）：脉冲实验 + 图恢复

1. 在 teleop 场景（悬停、臂在任意固定位形）里写一个**逐通道单位脉冲**脚本：
   对 M=28 个通道的每一个，注入单位脉冲（关节=目标角阶跃；力矩通道=脉冲力矩），记录 T=8 步（60 Hz）的状态响应矩阵；
2. 重复 N≥50 个 episode（不同臂位形/不同悬停高度）→ 汇总为 `q_corpus [N, 8, 28, 1]`；
3. 喂给 `estimate_corpus_base_matrices` + `solve_bilevel_chrono_inspre` → 恢复 `G_tilde`；
4. 与**物理已知链**对比（臂关节→CoM→力矩→姿态的边应恢复出来；桨→机体通道应是强边），算 F1/SHD。
5. 交付：`E1_report.md`（含 F1 数字 + 热力图 PNG）。这是新论文的第一个图。

### E2（第二周）：闭式反事实 vs PhysX

1. 取一条遥操作 episode，用 `module5.unified_pulse_space_manipulation(mode="node_clamp")` 钳制"臂关节"节点；
2. 重传播得到"机体状态反事实预测"；
3. 在仿真里真的让臂走那条被钳制的轨迹 → PhysX 实测机体状态；
4. 对比 R²，并逐节点验证**非后代不变性**（定理 5：无关通道应严格不变）。

### E3（第二周起）：无环条件做不稳定探测器

1. 我们实测过：静悬时控制器饱和（scale≈0.62、δpk≈7.8 N、wz=−0.188 rad/s）存在极限环——这是控制器反馈引入的"隐性环"；
2. 对比正常 episode 与饱和 episode 的 `D[V]` 对角线退化程度（定理 2 的 DAG 充要条件 D[R⁻¹]=I）；
3. 若能区分 → "因果无环条件 = 在线不稳定探测器"成立，这是两边都没有的新东西。

## 5. 分工与边界

- **你**：E1-E3 的仿真侧（脉冲注入、episode 采集、PhysX 真值对照）——全部在 teleop 管线上加脚本，**不修改 controller 核心逻辑**；
- **我方/课题组**：CausalPhi 引擎调用、图指标计算、论文撰写（core/ 模块直接 import 使用）；
- 数据格式约定：`torch.save` 为 `[N,8,28,1]` float32 的 `.pt`，通道顺序在文件头注释写死。

## 6. 与现有工作的关系（避免冲突）

- 与悬停调参**互补**：调参后 scale/δpk 数据正好是 E3 的"不稳定样本"来源，先调参再做 E3；
- 与遥操作采集**互补**：现有采集器产出的 episode 可直接转成 E2 的"事实轨迹"；
- 与抓取支线**无关**，不需等它。

## 7. 近期目标

E1 的 F1 数字 + 热力图 = 新论文 Figure 1；E2+E3 完成后，融合论文可投 RSS/CoRL（控制域），并回补 CausalPhi 的物理验证章节（其 CVPR 版本缺的正是这块）。
