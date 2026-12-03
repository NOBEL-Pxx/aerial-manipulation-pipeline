# 机载机械臂遥操作（M1）

1. 启动可视化：`& 'D:\Software\Miniconda3\envs\vla\python.exe' -u -X utf8 teleop_m1.py --accept --hold 1800`
2. 等待右侧面板显示 `M1 PASS`；自动验收完成后会切回 GUI 主臂。
3. 拖动 `M1 Leader Teleoperation` 的 6 个滑条，地面主臂与空中从臂应同向跟随。
4. 固定物理周期为 60 Hz；从臂单帧限速 0.02 rad，输入超时 100 ms 自动冻结。
5. 日志追加到 `teleop_m1.log`，含每 30 帧的关节误差、姿态和推力饱和状态。
6. 串口框架：加 `--source serial --serial-port COMx`；无设备会明确报错并回退仿真主臂。
7. 无窗口回归：加 `--headless --accept --hold 0`。
8. 采集：运行 `teleop_collect.py --hold 1800`，使用 Start Recording / Stop / Save / Discard；自动10秒采集加 `--collect-test`。
9. 校园接入：`--campus-usd <绝对路径>`；坐标、碰撞和资产约定见 `CAMPUS_INTEGRATION.md`。
10. 无人机手动飞行：加 `--manual-flight`（默认关闭）。W/S=±X、A/D=±Y、R/F=升/降、SPACE=急停同步；臂滑条照旧，可边飞边操作。
11. 手动层参数：`--manual-speed 0.30`（水平 m/s）、`--manual-vspeed 0.25`、`--manual-xy-limit 0.80`、`--manual-z-range 0.80,1.80`；`--manual-pad` 加 XInput 手柄（无设备会明说）。
12. 偏航：冻结控制器把 yaw 硬锁在 0，手动层只记录不生效（面板显示 `YAW_LOCKED`）；要偏航需单独立项改控制器。
13. 手动层协议/证据：`results/manual_flight_v1/`（protocol.md、README.md、selftest.txt、烟测 trace）；脱机自检 `python manual_flight.py`。
