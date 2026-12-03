# SPLIT_SPEC — 碰撞注入判据评测

登记时间：2026-11-15 21:22 (UTC+8)

## 1 数据来源

| 集合 | 用途 | 来源 | 是否本轮新跑 |
|---|---|---|---|
| D_positive | 正向对照（无接触） | `isaac_accept_run10`、`isaac_accept_run11` | 否，既有 |
| D_negative | 负向注入（预期接触） | `collision_S2_static` | **是** |

## 2 切分理由与"泄漏"边界

这是一个**判据评测**而非学习任务，因此不存在 train/test 意义上的过拟合风险。但仍需明确边界：

- **判据代码冻结**：`physics_accept.py`、`campus_clearance.py`、`campus_mesh_clearance.py`、`collision_probe.py` 在 S2 数据产生之前已写完，本轮不改其算法逻辑。若 S2 暴露代码缺陷必须修改，则**修改前先记录原始版本 sha256**，并在结果里标注"判据在该样本上经过一次修订"。
- **参数不调**：体素边长 0.75 m、包盒合并阈值 200 m、接触力阈值 1e-6 N 均不在看到 S2 结果后调整。
- **场景不挑**：goal 由模块自动选，不人为挑选"更容易撞"的建筑。

## 3 同源风险（必须承认）

S0/S1/S2 三条轨迹来自**同一个控制器、同一份校园 USD、同一个 seed=0**。S2 不是独立同分布样本，而是"同一系统关闭一个安全模块"的反事实。因此本评测的结论类型是**机制性（mechanistic）而非统计性**：它能证明"该判据在这种条件下看不到这个障碍"，不能给出"该判据在所有场景下的检测率"。

若要统计性结论，需多 seed + 多障碍尺寸的矩阵，本轮不做。

## 4 唯一操纵变量核对表

启动参数除 `WM_STATIC` 外逐字相同（对照 run10 命令）：

```
-x utf8 teleop_m1.py
--inspection <dir>
--playback-rate 8
--hold <见下>
--follower-asset assets/mounted_arl_so101_down_yaw_m90_candidate.usda
--campus-usd .../campus/lzu_yuzhong_v3.usd
--r3-udp-addr 127.0.0.1:47800
--r3-udp-hz 20
```

- S1（run10/run11）：无 `WM_STATIC`
- S2：`WM_STATIC=1`
- `--hold` 在 S2 缩短为 300 s（预期撞停后长时间无进展，无需长 hold）

## 5 预注册文件哈希

data_sha.json 在 S2 产物齐备后生成，记录：PREREG.md、SPLIT_SPEC.md、acceptance.md 以及全部 S2 产物的 sha256。
