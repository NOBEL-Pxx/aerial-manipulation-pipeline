# 校园v3自主巡飞验收

当前校园为网格视觉层+简化建筑碰撞层，不是3DGS。不得据此宣称NuRec或3DGS训练/深度/遮挡验证完成。

启动可见完整环线：
```
D:\Software\Miniconda3\envs\vla\python.exe -u -X utf8 teleop_m1.py --autopatrol --playback-rate 8 --hold 1800 --campus-usd C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat\campus\lzu_yuzhong_v3.usd
```

面板Autonomous Campus Lap进入自主模式；Teleop / Hold Here中止航线并在当前位置悬停。启动参数--autopatrol会自动切换并完整飞一圈。完成后返回悬停/遥操作模式。

环线由122栋建筑CollisionAPI包围盒自动计算，向外扩40m。最高视觉几何234.30m，巡航高度264.30m。先真实飞控起飞、飞到北侧环线起点，再按北→东→南→西→北闭环返回同一点；不改写无人机root pose进行移动。地面主臂留在起飞点。

--playback-rate 8是8倍可视化配速，物理积分始终1/60秒；界面和日志标注倍率。默认1倍。--headless --hold 0可做不渲染回归。

判定：全部7个目标到达（含起飞/入环），航点误差<0.8m且速度<0.5m/s，完整闭环起止实际位置相差<1m，状态有限，每帧距建筑碰撞包围盒>1.5m。包围盒净距不等于接触力验证；该高空路线不验证贴墙作业和地形碰撞。

证据：campus_patrol.log / campus_patrol_trace.npz / campus_patrol_leg*.png。轨迹包含实际位置、速度、姿态、航点误差、到环线距离、建筑壳净距、分配系数。

3DGS任务后续仍需Phase0样例渲染、mesh混合遮挡、深度、VRAM/FPS与落体穿透实验；没有GS资产与独立留出图像时不填造PSNR/SSIM/LPIPS。
