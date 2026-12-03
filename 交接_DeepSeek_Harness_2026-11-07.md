# 交接给 DeepSeek Harness：因果世界模型 × 机载机械臂

交接日期：2026-11-07。用户要求本轮完成后暂由 DeepSeek Harness 接手。**这是交接，不是要求继续跑旧实验。** 当前主线是因果世界模型；下一项优先处理正常工况误报，之后用新留出集复核。

## 0. 一句话现状

90°安装、真实柔顺抓取、几何/速度补偿、因果配对预测、小型动作修正器都已有实测；世界模型三组件已整合为只读影子管线。最新完成了同一物理模型下的充分激励/独立电机效率退化数据，但**两个健康检测器均验收失败：正常episode误报2/6**。不能部署或宣称已证明在线不稳定检测。

## 1. 工作目录、环境、铁律

主工作区（本轮所有新增代码和结果）：

```text
C:\Users\Administrator\Documents\ChatGPT\青苗计划
```

旧项目/基础资产/部分脚本内硬编码BASE：

```text
C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat
```

解释器、仿真、引擎：

```text
D:\Software\Miniconda3\envs\vla\python.exe
Isaac Sim 6.2 / Isaac Lab 3.0
C:\Users\Administrator\Downloads\CausalPhi_CVPR\core
Harness安装：D:\Software\DeepSeek_Harness
```

约束：

- 修改.py用edit/write/apply_patch工具，**禁止PowerShell字符串替换**，避免中文损坏。
- dt显式1/60；不使用sim.get_rendering_dt()；configclass不能setattr加字段；传warp张量用float32。
- 上游core不改；控制域适配另起文件。既有USD不覆盖，新方位/配置用新资产名。
- 保留有效CoM反矩前馈、现行分配模型和已验收基线。不能为了指标好看换yaw力臂或增益。
- 所有新物理推进必须打开Isaac Sim，英文面板，让用户确认；数值门槛与视觉确认分别记录。
- 新采集/训练/评测用新输出目录、新schema/source SHA，已有实验拒绝覆盖。
- 不从零训大RL/VLA，不替换已验证FIR，不承诺真机，不把普通ARX的等价重写归为CausalPhi独有收益。

## 2. 当前基线：不要退回旧资产

### 安装与控制

使用资产（必须显式传入，默认路径未全局切换）：

```text
assets/mounted_arl_so101_down_yaw_m90_candidate.usda
```

它将整条臂绕机身z轴转−90°，是用户多次确认的朝缺口方向。文件名仍含candidate，不表示尚未视觉确认。其引用：

```text
C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat\assets\mounted_arl_so101_down.usd
```

不要回退到旧ry180抓取支线，也不要重做旧缺口/桨几何任务。名义分配模型为baseline010：xy虚拟力臂 .10m，yaw ±.07Nm/N，四桨约束 .1–10N；视觉桨轴 .13m不等于现行物理推力线。**unsat_yaw010与sat_forced是旧诊断体制，不是默认模型。**

当前几何跟踪工况显式选择：

```text
--physical-grasp --causal-calibration-only --tool-tracking geometry_velocity
--follower-asset assets/mounted_arl_so101_down_yaw_m90_candidate.usda
```

上述calibration-only禁止抓取流程，保留柔顺驱动/张开夹爪。真正抓取需按对应抓取脚本参数运行，不能把校准成功当抓取成功。

### 已完成，避免重复

|项目|证据位置/结论|
|---|---|
|90°真实物理柔顺抓取|results/yaw90_grasp_v1；用户确认方向正确、夹持稳定；不是可视附件焊接|
|几何运动与净机体反作用分离|results/yaw90_kinematic_v3；geometry_velocity三组工具RMS约1.34mm，旧geometry约13.69mm；不是CausalPhi收益|
|新基线匹配预测|results/matched_causal_v4；150配置750对，剩余位置ΔR² .9982–.9991；不等于动作策略训练|
|关节/参考四路独立干预|results/separated_causal_v5；90配置，B−A直接、C−A参考、D−A总、D−B−C+A交互|
|小型动作修正器|同目录corrector；38→32→32→3，2403参数/网络，真实训练；18新配置机体RMS1.841→1.567mm，工具4.095→3.427mm|
|动作收益归因限制|完整先验对“仅参考先验”无显著增量；错配也未全面更差，不能称恢复臂图带来独特控制收益|
|W1三组件影子整合|results/world_model_w1w6_v1；node_clamp＋图掩码FIR＋原始流滑窗谱，三种子位置ΔR² .9946–.9967，组件累计计算 .361–.386s|
|C4当前基线静悬|上述目录current_static，三种子5s均通过：scale1、δpk<2.05N、原始|wz|<1.05e−7rad/s；仅局部无载静悬|

W1整合采用**原E2兼容的legacy固定参考/刚性夹爪工况**；当前geometry_velocity/柔顺工况另行验收。不能拿旧FIR直接替代新工况模型。详细限制读各README。

## 3. 最新交付：health_labeled_v2（先读这里）

首读：

```text
results/health_labeled_v2/README.md
results/health_labeled_v2/protocol.json
results/health_labeled_v2/evaluation.json
results/health_labeled_v2/integrity.json
```

数据：train3306–3308、validation3406–3408、test3506–3511。12配置、36个正常/故障episode＋12个正常空重复；目标每段24s，60Hz。**测试18个正常/故障episode全部完整**；训练中有预设物理包络中止，保留记录。

每配置从相同根/关节/飞控状态重放：normal、repeat、gain080、gain060。一个随机虚拟电机在7–9s发生已知效率下降，其他名义模型、控制器和计划保持一致。实际推力η×名义命令经同一A施加，故障不是切换yaw模型。

已知诊断激励包括小幅随机关节/参考轨迹与外部力/矩探针；相对V1乘 .1，幅度由**独立正常pilot2706**选定，未用V2故障结果选幅度。不要把这些探针命名为某个m/s风速。

### 数字（这是最终V2，不是V1）

|检测器|新故障报警检出|正常episode误报|正常窗口误报|激励覆盖|检出案例延迟中位|
|---|---:|---:|---:|---:|---:|
|rho|11/12=91.7%|2/6=33.3%|.0483%|100%|133ms|
|健康参考创新|8/12=66.7%|2/6=33.3%|29.37%|100%|50ms|

两者正常误报均发生于种子3507、3508。门槛：检出≥80%、正常episode误报≤10%、激励覆盖≥80%，所以**两者FAIL**。rho低窗口误报不代表低任务误报。Wilson区间很宽，不能拿6个正常案例保证长期误报率。

阈值只取正常验证episode最高分的最大值，并在评分测试集前冻结：rho=1.0324683362234277，innovation=1.5045100743962。连续3窗超阈值报警，60条转移窗口。CPU窗口更新p99约 .321ms，非传感通信端到端延迟。

所有正常配对和故障prefix均无持续性能越界。独立性能事件为位置误差>20mm、倾斜欧拉向量范数>.08rad、机身角速范数>.3rad/s任一持续12帧；真值不读取rho。

12个效率退化案例中只有2个性能事件：3507/.6、3509/.6。rho分别提前250ms、233ms；创新只在后者有250ms提前。**仅两例，不是12例通用预警。** 效率故障≠不稳定；没有性能事件的10例不能算预警成功。

输入在t_i施加，观测在t_i+dt可得；注入时刻用ceil(预定秒×60)/60，报警用步后时刻。已在评价中对齐，不要再少计一个dt。故障前已有报警，持续到故障后不算“新的正确检测”。

### 数据字段与禁止泄漏

每个seed的corpus.npz前缀normal/repeat/gain080/gain060：

- pre/post：[T,12]，世界位置3、速度3、Euler3、机身角速3。
- input：[T,17]，五臂目标5、参考p3/v3、已知probe力3/矩3。
- features：[T,35]，pre12、实际臂角5、角速5、**名义**电机4、已知probe6、旋转后的名义推力3。
- actuation：[T,10]，名义电机4、实际有效电机4、allocator scale、δpk。
- applied：[T,6]，保护后的实际关节命令。

η、故障时刻、实际有效电机量只作标签/来源，**不喂预测器或检测器**。健康创新算子仅正常训练数据拟合，验证也只用正常例选ridge。主检测为原始状态/命令的顺序历史回放，不读取post−factual在线不可得量。

integrity.json证明12配置的正常重复、初态差、计划差、pre/post连续性误差均为0；实际η标签和特征中的名义电机列独立核验通过。A、资产和控制器类AST跨组相同；三次启动质量实测均1.872kg。

## 4. 必须继承的负结果和旧报告纠错

1. **V1提前量撤回**：results/health_labeled_v1的强激励本身使正常机身角速持续越过 .3rad/s；原83ms中位提前量不可作退化预警。原评价保留，lead_time_audit.json记录撤回。V1的创新12/12检出不能替代V2。
2. **旧E3零残差bug**：results/harness_integration_audit/README.md。广播[60,28]与[1,1,28]形成[1,60,28]，xx[1:]空切片导致假零；另有源/目的行列约定问题。不能继续写“残差证伪/被慢模态吸收”。
3. 旧 .943/.621是不同yaw体制下可复现的离线关联，不是在线不稳定证明；rho<1不证明极限环，构造DAG对角也不证明物理稳定。
4. E1结构应写“6/8辨识块＋2块积分先验”，不是8/8全自动发现。旧积分先验归一化权重还存在单位问题，审计已记录，不要直接用旧权重算安全谱。
5. 图掩码FIR一致不等于样本效率提升；闭式结构算子预测未赢FIR；时间展开受控算子与ARX等价。小网络不是OSWAM式一步流匹配，W7旗舰模型仍未实现。
6. 别使用USD空BBox得到的假桨高度，别用视觉桨轴替代虚拟推力作用线，别回到旧手指方向/贴地方块几何死路。

## 5. 下一项工作（用户已授权继续方向，但本轮未开始实现）

**优先降低正常episode误报，再用全新留出集复核；不接管控制。**

建议执行顺序：

1. 先读V2原始正常分数、3507/3508误报时段及训练/验证分布；这6个测试seed现在属于“已看过的开发证据”，不能再作为改进后独立测试。
2. 只在训练和正常验证上研究参考模型偏差、上下文、坐标规范化/已知结构约束、阈值稳健性。可以检查绝对世界位置/高度等无关变量是否造成伪相关；**这是待验证假设，不是已定位根因**。
3. 保留原rho、原创新作为冻结对照。若引入因果结构局部化/物理平移不变性/条件化算子，应逐项消融，避免把普通辨识进步全归CausalPhi。
4. 先预注册新划分、阈值/持续规则、置信区间和漏检处理，扩展正常校准覆盖，再采未使用的新测试seed。不要用3506–3511调阈值追求PASS。
5. 报episode误报、窗口误报、检出、拒判覆盖、检出延迟、有效提前量样本数；原始和漏检均保留。新GUI继续显示是否通过；失败就FAIL，不联动飞控。

既有原始数据优先复用作训练/开发，不要把同一数据重采当新增证据。若需要继续W7或大幅改飞控，应先说明如何服务当前主线，不做无关算法堆叠。

## 6. 入口、复现与安全使用已有数据

关键新增脚本：

```text
health_fault_collect.py         # 配对η干预、源SHA、物理包络中止
run_health_fault_corpus.py      # V1：不要再在原目录运行
pilot_health_excitation.py      # 正常pilot选幅度，已有结果
run_health_fault_v2.py          # V2：固定旧划分/旧目录，新实验先改新路径
audit_health_corpus.py          # 配对/时序/标签/名义特征/来源检查
analyze_health_fault.py         # 健康算子＋冻结正常阈值＋独立测试评价
health_fault_view.py            # 英文结果面板
archive_health_validation.py    # v1/v2/pilot归档，含来源和上游SHA
```

只读核对既有V2（当前源码尚与采集SHA一致时）：

```powershell
Set-Location 'C:\Users\Administrator\Documents\ChatGPT\青苗计划'
& 'D:\Software\Miniconda3\envs\vla\python.exe' -X utf8 audit_health_corpus.py results/health_labeled_v2
```

analyze_health_fault.py默认曾指向V1，必须显式--root。**不要直接对已有V2再运行分析/采集**：已有evaluation.json/corpus.npz会拒绝覆盖，这是保护。新实验指定新目录和新protocol。

```powershell
# 示例：仅在你已创建新语料目录和预注册划分后使用
& 'D:\Software\Miniconda3\envs\vla\python.exe' -u -X utf8 analyze_health_fault.py --root results/你的新实验目录
```

若接手后改代码，旧audit的source_match可能因当前源码合法变化而失败；不能把它误认成旧数据坏了或直接删断言。用结果source/中的旧版和schema核验历史数据，新采集记录新的SHA。

已验证上游module5 SHA：

```text
e10231d5f260d6aac10f68ce71392ba0bc26e7c96d3e394fd8c84fa907d51b3f
```

完整上游/资产SHA见results/health_labeled_v2/dependencies.json；sha256.json已验证全部归档文件一致。模型wrapper SHA acbea5f4…、被引用基础USD SHA 4db91606…，不要改动。

## 7. 可视化与交接时的运行状态

用户对V2的确认：“看得清，方向和结果面板正常”。见results/health_labeled_v2/acceptance.json。

本次实际显示的窗口标题可能仍是 `Labeled actuator fault | fixed-model health validation`；代码后来仅加了v2标题后缀。**以面板内两项FAIL、两项误报33.3%识别V2**。图是独立新种子3606的真实物理重放，不是正式测试集；重放后恢复注入前悬停。

交接检查时，results/health_fault_v2_gui.log仍在追加悬停日志，最近到本地00:19左右；启动参数--hold1800，窗口会超时退出，不能当常驻软件。批量采集、分析和训练均已结束，没有待等待的新批任务。本轮未关闭用户已确认窗口，未终止任何未知进程。

进程命令行枚举Get-CimInstance遭到系统拒绝访问；可见两个python PID，但不足以可靠映射到窗口，因此不提供可直接kill的PID。接手请先查看实际窗口/日志，避免按名称杀掉全部python。GUI缓存、Kit日志可能写工作区外，运行需要相应环境权限。

若需重新展示，使用**全新GUI目录和新演示种子**（示例未执行）：

```powershell
& 'D:\Software\Miniconda3\envs\vla\python.exe' -u -X utf8 teleop_m1.py `
  --health-corpus --health-seeds 3706 --health-excitation-scale .1 `
  --physical-grasp --causal-calibration-only --tool-tracking geometry_velocity `
  --causal-output results/health_labeled_v2/gui_harness_3706 `
  --follower-asset assets/mounted_arl_so101_down_yaw_m90_candidate.usda --hold 1800
```

该命令依次做正常/重复/两档效率干预，GUI耗时约一分多钟；面板读取父目录V2冻结模型与阈值。不是新的策略接管、不是接触抓取。演示不能混入正式测试统计。

## 8. 给用户的接手话术

> 已读交接。接下来先降低健康监控的正常误报，保留当前90°安装与飞控基线。V2数据完整且激励充分，但rho和创新分数均未通过验收，我不会将它们接管飞控。改进只用训练/正常验证设计，再用新种子独立测试，最后打开Isaac Sim让你确认。

本交接文件和当前仓库结果足以直接接手；**不要继续引用旧交接中“E3全线在线闭环”“抓取未完成”“策略层完全空白”的过时表述。**
