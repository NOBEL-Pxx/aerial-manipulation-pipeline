# INDEX_外部协作 — 青苗计划（机载机械臂因果世界模型）给外部 Agent 的入口

> 生成：2026-11-10（Chief）｜用途：外部 agent 协作前的单文件索引。
> 原则：**只读已签件；新实验新目录 + 新 PREREG；不覆盖、不改 canonical。**

---

## 0. 根与环境

- **项目根（cwd 设这里）**：`C:\Users\Administrator\Documents\ChatGPT\青苗计划`
- **Python**：`D:\Software\Miniconda3\envs\vla\python.exe`（统一用这个，别用系统 python）
- **仿真**：Isaac Sim 6.2 / Isaac Lab 3.0，**headless**（`--headless`），CPU 物理/控制路径；GPU 只用于训练类任务
- **编码**：UTF-8 **无 BOM**；`.ps1` 纯 ASCII；改 `.py` 只用编辑器/写文件，**禁止 PowerShell 字符串替换**

---

## 1. 先读这五件（按序，读前两件就能判断边界）

| # | 文件 | 字节 | SHA256 |
|---|---|---|---|
| 1 | `交接_DSBot_群聊_2026-11-07.md` | 75,643 | `FB5FB3C2…`（总索引：铁律 / 主线状态 / results 速查 / 验收流程） |
| 2 | `research\技术路线_当前确认单_2026-11-10.md` | 6,694 | `70AD53A6…`（三层架构 + 五阶段 + 两处口径收窄 + VLA 的确切位置 + 当前状态） |
| 3 | `research\技术路线_三层架构_2026-11-06.md` | 7,596 | 路线定稿原文（三层架构 + 阶段 0–4 判据） |
| 4 | `results\oswam_round10\README.md` | 24,730 | `2B6C0AD5…`（最近一次「完整判定」的样板：IAE 定义、三臂、配对统计、判 C） |
| 5 | `results\oswam_round11\README.md` | 11,093 | `153CA2AE…`（最近一次「闸前终止」的样板：怎么诚实停在预注册处） |

配套的判定/签收件（同一 block 内）：
- `results\oswam_round10\JUDGE_STAGE_R10_SIGNOFF.md` 18,937 / `98507E59…`
- `results\oswam_round11\JUDGE_ROUND11_R12_GATE_RULING.md` 6,763 / `F9A18BFE…`

---

## 2. 目录地图

```
青苗计划\
├─ 交接_*.md                     历史交接（DSBot 群聊、CODEX、阶段 0/1 验收记录）
├─ research\                     文档（不改已签结论）
│   ├─ 技术路线_三层架构_2026-11-06.md / 技术路线_当前确认单_2026-11-10.md
│   ├─ 因果世界模型_不足与改进路线_2026-11-06.md
│   ├─ 阶段2_文献_baseline\       OSWAM/AIR-VLA/benchmark/Cosmos-MoWorld/VISTA 五份定位
│   │                            + 阶段 3 选型两份（GS 重建选型、GLB 复核与 GS 局部增强）
│   ├─ 阶段2_论文\
│   └─ westlake-campus-game\
├─ results\                      实验 block（每个 block 自带 README/result/acceptance/data_sha）
│   ├─ oswam_round1 … oswam_round11   因果先验线（round10 判 C；round11 闸前停）
│   ├─ r3_glb_enu\ r3_pair_consistency\ r3_frontend_unity\ r3_campus_switch\   ← 阶段 3 已签
│   ├─ r3_gs_prop\               ← 阶段 3A 道具级 GS（PREREG 已落、待 Judger「开」）
│   ├─ r4_orchestration\         ← 阶段 4 最小六技能编排（pass_with_caveat）
│   ├─ grasp_1p7\ w7_2p4c_suite\ ← 抓取与 8 任务套件
│   ├─ ceiling_r11\              ← 2026-11-10 新增：扰动引入的 IAE 池（登记性数字）
│   └─ （其余 100+ block：阶段 0/1 各项、消融、健康监控、通信等）
├─ assets\  baselines\  workbench_build\  refine-logs\
└─ *.py                         根目录脚本（约 280 个；见 §3）
```

---

## 3. 代码地图（谁禁改、谁可复用）

**禁改（canonical）**
- `teleop_m1.py` **119,403 / `3D35EB95…`**：仿真 + 控制入口（FlightController、CLI）
- `w7_2p4c_tasks.py` **45,546 / `29CFD3C2…`**：任务模块 canonical
- 各轮已签 block 里的 `source/` 副本与 `acceptance.json` / `data_sha*.json`

**可作为模板复用（复制到新目录再改）**
- `oswam_round<N>_closedloop.py` / `oswam_round<N>_run.py`：逐轮 runner + 驱动（每轮 SHA 冻结）
- `results\<block>\source\`：该轮实际使用的任务模块/teleop 副本（已带当轮补丁）

**已签判定数据**
- `results\<block>\closed_loop\<arm>\seed_<id>\{command.json, summary.json, data.npz, diag.npz, console.log}`
- 每个 block 顶层有 `data_sha_*.json`（manifest：files/pins/三分法）+ `ACCEPTANCE_*.json`（SHA 链）

---

## 4. 外部 agent 的硬边界

1. **只读**已签 block 与 canonical；任何改写都会破坏 SHA 链（acceptance/manifest 逐件现算）。
2. **新实验新目录**：`results\<new_block>\`，自带 `PREREG.md`（跑前落盘）+ `README.md` + `acceptance.json` + `data_sha.json`。
3. **预注册先行**：PREREG 经审「开」前不写实验代码；判据/阈值/窗口写死，事后只接受写明「停在看到哪批数据之前」的 addendum。
4. **禁止事后子集**：子集统计只作登记性事实。
5. **结论不外推**：单档/单 seeds 集的结论不得外推到其他扰动形态、整条曲线或真机。
6. **不训大 RL/VLA**；不承诺真机；渲染层改动不得回跑因果结论。
7. **每 trial 证据**：`command.json` 必须显式带参（g / c\* / 档位 / 扰动参数），缺证据该 trial 作废。
8. **失败照记**：负结果照原样落盘，不换点、不放阈值、不重跑挑选。

---

## 5. 当前状态（2026-11-10 16:40）

| 项 | 状态 |
|---|---|
| 因果先验线（round1–11） | round10 **判 C**（签收件 v1.1 18,937 / `98507E59…`）；round11 **停在 Phase 0 闸前**（裁决件 6,763 / `F9A18BFE…`，不判 A/B/C） |
| 关键登记数字 | 扰动引入的 IAE 池 = **8.758795 mm·s（占 97.21%）**；A 门（≤0.80×A0）只需回收池的 **20.6%**（`results\ceiling_r11\ceiling_r11.json` 3,522 / `21AA18A4…`） |
| 阶段 3 | 3.1 GLB→USD+ENU（`88EE0F2E…`）、3.2 双视口（`D4A5C2EF…`）、Unity 前端（`39F77D68…`）与双校区（`FE7DF4C3…`）已签；**3A 道具级 GS PREREG 待审**（`results\r3_gs_prop\PREREG.md` 4,912 / `DF80AD3A…`） |
| 阶段 4 | 最小六技能编排闭环 pass_with_caveat（`results\r4_orchestration\`） |
| 论文 | 方法创新口径 = CausalPhi 结构作耦合前馈补偿 + 执行态覆盖感知切换 + 相位分工；负结果只作附属 |

---

## 6. 给外部 agent 的一句话

**先读 1、2 两件，再只在你自己的新目录里工作；要动任何 `results\<已签 block>\` 或 canonical 文件，先问主控（Chief）。**
