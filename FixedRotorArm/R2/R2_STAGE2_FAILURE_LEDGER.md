# R2 Stage 2 失败记录

日期：2026-11-28  
原则：失败运行保留目录，不覆盖；失败原因写清，不用“调增益”掩盖模型错误。

## 1. PAC 论文参数分支

### F2-01 物理质量未改，机器人向上发散

- 运行：`pac_paper_params/runs/free_flight_20261128_174436`
- 现象：控制器 `mass=2.8`，MuJoCo `robot` body 仍 2.0 kg；悬停推力按 2.8 kg 给，物理模型按 2.0 kg 响应，净升力导致 z 从 1.0 m 冲到 40.7 m。
- 求解器：7,500 次调用中 status 0 仅 1 次，status 4 共 7,499 次。
- 修正：在 `PaperFreeFlightInterface.__init__` 设置 `model.body_mass[body_id]=2.8`、`model.body_inertia=[0.115,0.114,0.194]`，并 `mj_setConst`。
- 判定：`MODEL_MISMATCH`，不是控制器参数问题。

### F2-02 参考四元数未对齐初始 yaw

- 运行：`free_flight_20261128_174642`
- 现象：物理质量已修，但参考四元数为 identity；模型初始 yaw 30°，产生约 30° 姿态阶跃，NMPC 差动推力饱和；4 s 落到 `[1.449, -2.791, 0.217]`。
- 求解器：status 0 共 7,057 次，status 4 共 443 次。
- 修正：参考四元数改为 `[cos15°,0,0,sin15°]`，与模型 trim yaw 一致。
- 判定：`REFERENCE_FRAME_MISMATCH`。

### F2-03 `control_weight=1e-6` 使 QP 近奇异

- 运行：`free_flight_20261128_174835`
- 现象：论文无输入罚，直接取 `1e-6` 使 acados QP Hessian 病态；前 2 s 尚可，之后控制量冻结，4 s 坠地到 `[-2.38, 0.943, 0.347]`。
- 求解器：status 0 共 155 次，status 4 共 7,345 次。
- 修正：改用 `control_weight=1e-4` 作数值正则化；正式运行 7,500/7,500 status 0。
- 判定：`NUMERICAL_REGULARIZATION`，不是论文原值；报告中已标注。

### F2-04 阻抗更新间隔与 250 Hz 控制率不匹配

- 作者代码把阻抗更新硬编码为每 10 个控制步；100 Hz 时对应 0.1 s，250 Hz 时只对应 0.04 s。
- 修正：`impedance_update_every=25`，保持 0.1 s 阻抗更新周期。
- 判定：`CONTROL_RATE_PARAMETERIZATION`，不改变 PAC 公式。

### F2-05 论文缺失执行器/几何参数

- 论文没有给执行器推力/速率上下限、末端 offset、质心 offset；本次用作者仓库值和零，标 `ASSUMED_FOR_REIMPLEMENTATION`。
- 不能把该分支称为“完全按论文参数”。
- 判定：`PAPER_PARAMETER_GAP`，按 Stage 2 规则停在 `PARTIAL_PAPER_PARAMETER_RECONSTRUCTION`。

## 2. CA-NMPC

### F2-06 无官方代码

- arXiv、作者主页、TU Delft Repository 均未找到官方实现；只能从论文正文重建。
- 影响：所有公式实现、`H` 矩阵、执行器、接触模型无法与作者代码逐行核对。
- 判定：`NO_OFFICIAL_CODE`，实现分类只能是 `INDEPENDENT_PAPER_REIMPLEMENTATION`。

### F2-07 臂惯量第一次不满足三角不等式

- 第一次 XML 用 `diag=[8e-7,7e-5,1e-4]` 时 MuJoCo 报 `A+B>=C` 不满足，模型加载失败。
- 修正：改为 `diag=[8e-7,7e-5,7e-5]`，加载成功。
- 判定：`MODEL_CONSTRUCTION_ERROR`，已修。

### F2-08 模型只有几何占位，没有执行器/接触

- 主模型 `underactuated_arm.xml` 无 actuator、无墙；G0 扩展模型已补关节 motor、4 个旋翼 `general` 执行器、墙面和末端球。
- 已补：几何 `H`、悬停配平、差动推力符号、旋翼一阶执行器与 0–4 N 饱和、自由-base 关节反作用、关节 Eq (6)、墙面法向/摩擦方向。
- 仍缺：论文 CAD 惯量、论文旋翼倾角/推力系数/真实电机动态、接触弹簧-阻尼/μ 标定、严格动量守恒。
- 判定：`MODEL_INCOMPLETE_ADVANCED`，G0 只能到 `G0_ADVANCED_PARTIAL`。

### F2-09 自由落体位置与连续解析差 0.49 mm

- MuJoCo 半隐式 Euler 与连续解析 `0.5gt²` 的离散差，速度一致到 1e-15。
- 判定：`DISCRETIZATION_NOTE`，不是模型错误；若要做严格对照，改用离散积分式。

### F2-11 第一次 G0 脚本把整机质心解析式写错

- 初版误算为 `0.05 + 0.02*0.1025/0.828`，得到 `0.05248 m`，与 MuJoCo `0.00368 m` 相差 `0.0488 m`。
- 原因：base 质量 0.808 kg 位于原点，整机质心是质量加权平均，不是“臂根部 0.05 m 加臂质心偏移”。
- 修正：`0.02*(0.05+0.1025)/0.828 = 0.0036836 m`，误差降到 `1.11e-16 m`。
- 判定：`ANALYTIC_FORMULA_ERROR`，不是模型错误；若未发现会把一个正确模型误判成 4.9 cm 质心错误。

### F2-12 第一次 G0 接触脚本混入臂 capsule 接触与 frame 布局错误

- 末端球半径 0.01 m 时，臂 capsule 在深穿透下也撞墙，`ncon` 从 1 变 2，法向力不是单一工具接触。
- 同时 `contact.frame` 是长度 9 的数组，初版按行/列取错，导致法向向量出现 `[-1,1,0]` 这种非单位向量，摩擦方向也读错。
- 修正：关闭臂 capsule 碰撞（`contype=0 conaffinity=0`），只保留末端球；按 `frame.reshape(3,3)` 的行取 normal/tangent；摩擦测试改用 `+y` 相对速度，得到 `friction_y=-0.8006 N`。
- 判定：`CONTACT_TEST_ARTIFACT`，已修；当前只证明方向，不证明摩擦系数标定。

### F2-13 v3 阶跃时间常数拟合符号写反

- 初版对 `log(1−f/cmd)` 拟合得到斜率约 `−20`，却用 `tau=−polyfit`，输出 `+20.2027 s`，与 `t63=0.051 s` 明显矛盾。
- 修正：改为 `tau=−1/slope`，得到 `0.049498 s`，与 `0.05 s` 设定一致。
- 判定：`ANALYTIC_FORMULA_ERROR`，已修；不改模型。

### F2-14 v3 饱和判据阈值过严

- 初版用 `np.allclose(f, 4.0, atol=1e-9)`，6 N 命令下实际 `3.9998326 N`，被误判为未饱和。
- 修正：改为 `3.9995 ≤ f ≤ 4.000000001`，并补 1/2/3/4/4.5/5/6 N 扫描；4.5 N 以上稳定在 `4.000 N`。
- 判定：`TEST_TOLERANCE_ERROR`，已修；`3.9998326` 是执行器 filter 在 0.1 s 尚未完全到限幅的瞬态，不是饱和失效。

### F2-15 v3 自由-base 动量诊断口径不一致

- 用 `cvel` 逐 body 重构得到 `max P=5.45e-4 N·s`、`max L=7.25e-5 N·m·s`，看起来像明显不守恒；但同一段 1 s 内整机质心漂移只有 `2.7e-9 m`，末态 `cvel P=3.0e-10`、`L=1.45e-11`，COM 有限差分线动量最大 `2.78e-8 N·s`。
- 原因：起始瞬态的 `cvel` 重构与 MuJoCo 半隐式积分状态不同步，属于诊断伪影；不是关节 motor 约束或模型质量错误。
- 判定：`DIAGNOSTIC_ARTIFACT_NOT_MODEL_ERROR`；不把“末态近零”写成“严格动量守恒已证明”，严格守恒仍标 `NOT_PROVEN`。

## 3. AM-Planner

### F2-10 本阶段未重新运行

- `R2_AM_PLANNER_CLOSURE.md` 仍保留 `CLOSURE_PENDING` 的既往状态；本阶段只做归档边界说明，没有重跑 grasp/lift，也没有四状态审计。
- 判定：`NOT_RERUN`，不得标“论文场景已复现”。

## 4. 继承的 Stage 1 失败（仍有效）

- PAC 原生 Windows 无 pixi 官方路径；WSL 中文路径 `$PWD` 不更新；用 ASCII 软链接解决。
- GitHub 直连失败；`ghproxy.net` 403、`gitclone.com` 502；`gh-proxy.com` 可用。
- acados 官方要求 cmake ≥3.20，实际 3.16.3；仍可构建，属环境偏差。
- 官方 viewer 在 Xvfb 中不关闭；`xdotool windowclose` 触发 `X Error BadDrawable`；正式运行用 no-op viewer shim。
- Stage 1 `metrics_v1.json` 把 15,000 行含 decimation 零值一起平均，solve time 0.032 ms 错误；已修正为 0.320 ms，旧文件保留。
- PAC 仓库无 LICENSE；不能公开再分发；需作者许可。

## 5. 结论

Stage 2 的实际失败集中在三类：

1. 物理模型与控制器参数不一致（F2-01、F2-02）；
2. 数值实现边界（F2-03、F2-04、F2-09）；
3. 论文/代码缺失导致的不可核对（F2-05、F2-06、F2-08）；
4. G0 脚本的解析式/接触测试伪影（F2-11、F2-12），已修正，不改变模型结论；
5. G0 v3 的符号/阈值/动量诊断口径（F2-13、F2-14、F2-15），已修正或降级为 `DIAGNOSTIC_ARTIFACT`，不改变模型结论。

没有出现“通过调力控制增益掩盖模型错误”的情况；CA-NMPC 也没有在模型未完成时启动控制器调参。
