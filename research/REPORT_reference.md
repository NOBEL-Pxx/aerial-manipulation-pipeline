# 参考项目初审与本轮边界

2026-11-06。本轮用户明确验收为校园v3建筑群外围自主巡飞一圈。该验收复用现有网格校园，不是校园级3DGS重建，也不表示Phase0/1通过。

Westlake仓库已克隆至research/westlake-campus-game，commit `179eb66bc408e66090b72848653aa5d6cdff270c`。阅读package.json、README、docs/reconstruction-notes.md、docs/known-limitations.md及shared/world.ts、navigation-geometry.ts。

| 项目 | 源码核对 |
|---|---|
| 渲染栈 | Three.js 0.186.1、TypeScript、Vite；Socket.IO客户端/服务器 |
| 资产 | 图纸描图+参数化自制几何，Canvas纹理、固定随机种子植被；不是GS扫描重建 |
| 碰撞 | shared/world.ts的insideBox/水域/桥面与navigation-geometry.ts；服务端判定角色移动，不是PhysX刚体接触 |
| 尺度限制 | 参考项目明确将测绘精度、尺寸偏差和控制点精度标UNVERIFIED |
| 可迁移 | 共享场景数据、路线/状态提示、地标视角、总览、碰撞/视觉同源参数 |
| 不可直接迁移 | 游戏化角色碰撞、2D导航与网络移动不能代替无人机动力学、传感器、机械臂接触 |
| 性能 | 未在本机启动其浏览器性能测试；不引用README功能数字当FPS实测 |

来源：[源码](https://github.com/Westlake-AGI-Lab/westlake-campus-game)。

用户提供朱睿等《基于KML和虚拟地球的三维数字校园研究——以兰州大学为例》已用pdftotext读取正文；文字层部分英文字母和数字损坏，不据乱码摘数值。可辨识方法：校园底图/建筑高度/纹理采集，KML粗模+SketchUp细模，三级静态LOD，虚拟地球API与分层发布；研究提供漫游、查询与路线分析，非3DGS、非刚体飞行接触仿真。其分级表示与统一坐标可作架构参考，不能替代当前地图尺寸实测。

本机安装清单发现isaacsim.replicator.nurec_utils 0.1.3，extension.toml依赖omni.rtx.spg，存在render/eval/manifest工具。仅是安装证据，尚未加载样例并渲染，不能判Phase0通过。[官方说明](https://docs.isaacsim.omniverse.nvidia.com/latest/assets/usd_assets_nurec.html)。

技术路线暂选C作为待实测方案：NuRec视觉层+独立碰撞壳。若Phase0不可用再评估网格路线B；当前v3只提供网格基线。文献表、NuRec样例能力实测、留出视角指标、一栋楼重建与校园流式设计尚未完成，应按任务书分阶段推进。
