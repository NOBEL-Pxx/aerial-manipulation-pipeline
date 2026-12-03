# 碰撞正样本临界挑战集（2026-12-03）

控制器、停止预测器、姿态界及 10 mm 假设余量均冻结。两组独立进场 seed=2027/2203，每组四条件。预测在首次制动步前保存，评分含停止后物理；每例姿态评分窗口 480 步（8 s）。最后一例物理记录已落盘，GUI 仍保留展示，进程退出状态须与数据完成区分。

|速度命令 m/s|拒绝距离 m|两组接触帧数|候选预测|
|---|---|---|---|
|0.35|0.400|72 / 67|均危险|
|0.35|0.475|0 / 0|均危险：保守拒绝|
|0.70|0.600|8 / 7|均危险|
|0.70|0.800|0 / 0|均无接触|

同一组标签对照：任意旋转包络（立方体支撑上界 433.013 mm）危险漏放 0/4、保守拒绝 4/4；制动前姿态候选界（约 326.5 mm）危险漏放 0/4、保守拒绝 2/4。危险检出 4/4，安全放行 2/4。减少两次保守拒绝，但尚有两例低速安全工况未放行。所有案例姿态箱违反帧数为零，实际支撑约 275.8–287.9 mm。

这只是八例有限窗口实验。SHADOW 预测未接管控制；“判为危险”不代表已经实际阻止碰撞。实际正样本仍执行原冻结制动以获得标签。姿态跟踪假设未获形式化保证，10 mm 是测试余量，不是已映射核准的 PhysX 接触偏置，因此不能声称连续安全认证。

原始依据：各 entry 的 pose_prediction_before_brake.json、body_pose_frames.jsonl、contact_probe.json、contact_pairs.jsonl；汇总 score.json / metrics.json / comparison.json。重算：

```powershell
& 'D:\Software\Miniconda3\envs\vla\python.exe' r3_collision_inject_20261115/score_pose_bound_validation.py results/pose_collision_challenge_20261203
& 'D:\Software\Miniconda3\envs\vla\python.exe' r3_collision_inject_20261115/summarize_collision_challenge.py
```

不使用本挑战集再调余量后宣称盲验。主线转向成熟规划器与 Isaac 实际执行闭环，停止包络作为影子服务保留。
