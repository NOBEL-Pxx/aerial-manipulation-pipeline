# REPRO_TABLE_II — IL 消融状态

- 记录时间：2026-11-27（UTC+8）
- **状态：`BLOCKED_NO_CHECKPOINT_DATA_STRIKE_CONFIG`**
- 本文件只记录论文档位、代码入口与缺失资产；**没有运行任何 IL trial，也没有补造成功率/cost/迭代数**。

---

## 1. 论文 Table II 的档位

论文报告的比较对象包括：

- `Baseline (Complete Ablation)`
- `Learned Points Guidance + Relaxation`
- `Two-Point Guidance (No Relaxation)`
- `Two-Point Guidance + Relaxation (Ours)`
- `Four-Point Guidance + Relaxation`
- `Six-Point Guidance`

论文还报告了 roll `25°/40°/55°` 与 `40° (OOD)` 条件；HTML 表头存在残缺，正式 PDF 的列定义尚未逐列闭合（台账 `R0-F23`）。因此本文件不声称已核对全部列名。

---

## 2. 代码入口与缺失资产

| 对象 | 事实 |
|---|---|
| `IL_guided_0.launch` | `mode=1` + `misc/il/strike_single_stage.yaml` |
| `IL_guided_1.launch` | `mode=1` + `misc/il/strike.yaml` |
| checkpoint | 主仓库只有 workspace/forward 网络权重；无 `Polynomial-DiT` IL checkpoint |
| 数据 | 无作者训练数据集 |
| `strike` 配置 | 无作者完整两阶段/四点/六点配置证据 |
| `MultiLayerOpt` | 只是代码级多层优化开关，**不等于**关闭 IL；不能拿 `write/pull` 的 `MultiLayerOpt=False` 冒充 IL 消融 |

外部 `Polynomial_DiT-main` 目录存在，但本轮没有完成 checkpoint 的定位、加载与 SHA-256 校验；不能把目录存在当成“权重已就绪”。

---

## 3. 为什么没有执行

1. 没有 checkpoint，无法得到 IL 引导点；
2. 没有训练数据，无法校验输入分布/归一化；
3. 没有作者 `strike` 两阶段/四点/六点配置，无法保证同一优化预算；
4. Table II 的成功率需要同一 roll、同一任务、同一预算下多次运行；当前没有这些条件。

因此 `TABLE_II_IL_STATUS` 保持 `BLOCKED_NO_CHECKPOINT_DATA_STRIKE_CONFIG`。在获取并校验 checkpoint、数据与 `strike` 配置前，任何 IL 数值都只能是编造或不可比。

---

## 4. 最小执行条件

- 下载并校验 `Polynomial-DiT` checkpoint（SHA-256、输入/输出维度、训练配置）；
- 获取作者训练数据或至少确认归一化参数；
- 获取 `strike` 的 `Two-Point / Four-Point / Six-Point` 与 relaxation 配置；
- 固定 `strike` 的 roll、初始位姿、目标、优化预算；
- 每个档位重复同一组 roll/task，报告成功率、cost、jerk、迭代数、运行时间；
- 不得把 `MultiLayerOpt=False` 或 `write/pull` 诊断结果当作 IL 消融。
