# -*- coding: utf-8 -*-
"""M1: same-scene SO-101 leader -> aerial SO-101 follower teleoperation."""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
import traceback

os.environ["OMNI_KIT_ACCEPT_EULA"] = "YES"

from isaacsim import SimulationApp


PARSER = argparse.ArgumentParser(description="M1 aerial manipulator teleoperation")
PARSER.add_argument("--headless", action="store_true")
PARSER.add_argument("--source", choices=("sim", "serial", "replay"), default="sim")
PARSER.add_argument("--serial-port", default=None)
PARSER.add_argument("--accept", action="store_true", help="run the numerical M1 acceptance sequence")
PARSER.add_argument("--hold", type=float, default=1800.0, help="GUI hold time after acceptance")
PARSER.add_argument("--settle", type=float, default=15.0, help="maximum pre-hover stabilization time")
PARSER.add_argument("--collect-test", action="store_true", help="record one 10-second moving-arm episode")
PARSER.add_argument("--campus-usd", default=None, help="optional campus USD reference; units must be meters, Z up")
PARSER.add_argument('--rate-filter-hz', type=float, default=2.0,
                    help='body-rate feedback low-pass cutoff; 0 reproduces unfiltered baseline')
PARSER.add_argument('--run-tag', default='diagnostic')
PARSER.add_argument('--gripper-test', action='store_true')
PARSER.add_argument('--hover-diagnostic',type=float,default=None)
PARSER.add_argument('--hover-controller',choices=['baseline','v2','v3'],default='v3')
PARSER.add_argument('--com-ff-mode',choices=['manual','none','adaptive'],default='manual',
    help='0.5 ablation CoM feedforward arm; manual uses the untouched legacy FlightController')
PARSER.add_argument('--com-ff-ablation',action='store_true',help='0.5 three-brothers CoM feedforward ablation run')
PARSER.add_argument('--w5-domain',action='store_true',help='0.4 W5 domain randomization corpus (payload/actuator/wind)')
PARSER.add_argument('--w5-wind-calibration',action='store_true',help='0.4 W5 wind drag model calibration run')
PARSER.add_argument('--w5-payload-g',type=float,default=0.0)
PARSER.add_argument('--w5-actuator-gain',type=float,default=1.0)
PARSER.add_argument('--w5-wind-mps',type=float,default=0.0)
PARSER.add_argument('--mpc-arm',choices=['baseline','g','refit'],default='baseline',help='1.4 graph-informed MPC arm')
PARSER.add_argument('--mpc-accept',action='store_true',help='1.4 MPC acceptance measurement run')
PARSER.add_argument('--mpc-gui',action='store_true',help='1.4 MPC GUI shell (display only, non-headless)')
PARSER.add_argument('--mpc-gui-output',default=None,help='1.4 GUI shell output dir (gui_result.json)')
PARSER.add_argument('--grasp-1p7',action='store_true',help='1.7 grasp closed loop: GRIP_CENTER + contact torque (replaces physical_grasp for this run)')
PARSER.add_argument('--w7-2p2',action='store_true',help='2.2 three-way closed loop: hover + arm trajectory tracking via action chunks')
PARSER.add_argument('--w7-2p2-arm',choices=['causal','learned','noise'],default='causal')
PARSER.add_argument('--w7-2p2-seed',type=int,default=5101)
PARSER.add_argument('--w7-2p2-output',default=None)
PARSER.add_argument('--w7-2p2b-collect',action='store_true',help='2.2b closed-loop corpus collection: healthy baseline tracking (no corrector in loop)')
PARSER.add_argument('--w7-2p2b-seed',type=int,default=5201)
PARSER.add_argument('--w7-2p2b-output',default=None)
PARSER.add_argument('--w7-2p5-prior',choices=['none','causal','learned'],default='none',help='2.5 prior injection arm (none=B, causal=A, learned=C)')
PARSER.add_argument('--w7-2p5-lambda',type=float,default=0.5,help='2.5 prior weight: z=(1-lambda)*a_prior')
PARSER.add_argument('--w7-2p5-amp',type=float,default=None,help='2.5 OOD reference amplitude (default 0.02)')
PARSER.add_argument('--w7-2p5-freqs',default=None,help='2.5 OOD reference freqs comma-separated (default FREQS[:5])')
PARSER.add_argument('--w7-2p2b',action='store_true',help='2.2b three-way closed loop rerun: retrained corrector (prior frozen)')
PARSER.add_argument('--w7-2p2b-eval-arm',choices=['causal','learned','noise'],default='causal')
PARSER.add_argument('--w7-2p2b-eval-seed',type=int,default=5101)
PARSER.add_argument('--w7-2p2b-eval-output',default=None)
PARSER.add_argument('--w7-2p4-collect',action='store_true',help='2.4 DAgger rollout: corrector in loop + expert relabel (noise prior)')
PARSER.add_argument('--w7-2p4-collect-seed',type=int,default=5301)
PARSER.add_argument('--w7-2p4-collect-output',default=None)
PARSER.add_argument('--w7-2p4-collect-model',default=None)
PARSER.add_argument('--w7-2p4-collect-mode',choices=['corrector','corrector-det','corrector-60hz','healthy10hz'],default=None)
PARSER.add_argument('--w7-2p4-eval',action='store_true',help='2.4 eval: closed-loop trainable corrector alone (noise prior)')
PARSER.add_argument('--w7-2p4-eval-seed',type=int,default=5101)
PARSER.add_argument('--w7-2p4-eval-output',default=None)
PARSER.add_argument('--w7-2p4-eval-model',default=None)
PARSER.add_argument('--w7-2p4-inject',action='store_true',help='2.4 recovery diag: +0.03 rad step injection at t=180')
PARSER.add_argument('--w7-2p4b-eval',action='store_true',help='2.4b 60Hz online replan eval (r3 corrector)')
PARSER.add_argument('--w7-2p4b-eval-seed',type=int,default=5101)
PARSER.add_argument('--w7-2p4b-eval-output',default=None)
PARSER.add_argument('--w7-2p4b-eval-model',default=None)
PARSER.add_argument('--w7-2p4b-arm',choices=['stoch','det'],default='det')
PARSER.add_argument('--w7-2p4b-inject',action='store_true',help='2.4b recovery diag: +0.03 rad step injection at t=180')
PARSER.add_argument('--w7-2p4c-task',choices=['wind','payload','act','track','place','push','hover'],default=None,help='2.4c suite task')
PARSER.add_argument('--w7-2p4c-dist',choices=['wind','payload','act','none'],default='none',help='2.4c hover randomized tier disturbance (applied before settle)')
PARSER.add_argument('--w7-2p4c-arm',choices=['corrector','baseline','pexpert','phasegate'],default='corrector')
PARSER.add_argument('--w7-2p4c-gate',choices=['spec','recover-expert'],default='spec',
    help='phasegate 模式：spec=hold/运输→P 专家、tracking/approach/扰动→修正器；'
         'recover-expert=②⑥⑦⑧ 只在扰动窗(120-179)用 P 专家，其余帧修正器')
PARSER.add_argument('--w7-2p4c-seed',type=int,default=5111)
PARSER.add_argument('--w7-2p4c-output',default=None)
PARSER.add_argument('--w7-2p4c-model',default=None)
PARSER.add_argument('--w7-2p4c-level',type=float,default=None,help='2.4c disturbance level override (wind m/s or payload g)')
PARSER.add_argument('--w7-2p4c-place',action='store_true',help='2.4c place task: add Post2 target pedestal')
PARSER.add_argument('--w7-2p4c-place-v2',action='store_true',help='2.4c place v2 control law (rate-limited descent + in-place release); protocol results/w7_2p4c_0deg_place_v2/protocol.md')
PARSER.add_argument('--w7-2p4c-place-v3',action='store_true',help='2.4c place v3 align law (P from swept gains + deadband + trapezoid + freeze verify); protocol results/w7_2p4c_0deg_place_v3/protocol.md')
PARSER.add_argument('--w7-2p4c-place-v4',action='store_true',help='2.4c place v4 (v3 rev1 + per-frame descend xy gain .08 + release settle gate); protocol results/w7_2p4c_0deg_place_v4/protocol.md')
PARSER.add_argument('--w7-2p4c-push',action='store_true',help='2.4c push task: beam + payload cube on beam')
PARSER.add_argument('--t4-ident',action='store_true',help='④ v3 对准律小信号辨识（抓取→hold→ref 正弦/阶跃激励，只记数不改判据）')
PARSER.add_argument('--t4-ident-seed',type=int,default=5121)
PARSER.add_argument('--t4-ident-output',default=None)
PARSER.add_argument('--t5-v2',action='store_true',help='⑤ 推 二版控制律（滑越防护+物体实测x制动+抬升断触；protocol results/w7_2p4c_0deg/t5_v2/）')
PARSER.add_argument('--t5-v2-output',default=None)
PARSER.add_argument('--t5-tip-anchor',action='store_true',help='⑤ 方案 3：用闭合指尖端面做接触锚点（替换内表面锚点）；需配合 --t5-v2')
PARSER.add_argument('--t5-v4',action='store_true',help='⑤ 推 四版控制律（防楔入 + 力闭环 1.5N + 俯仰前馈）；protocol results/w7_2p4c_0deg/t5_v4/')
PARSER.add_argument('--t5-v4-output',default=None)
PARSER.add_argument('--t5-v5',action='store_true',help='⑤ 推 五版控制律（方向分辨 F_x 力环 + 骑顶上限闸）；protocol results/w7_2p4c_0deg/t5_v5/')
PARSER.add_argument('--t5-v5-output',default=None)
PARSER.add_argument('--t5-v6',action='store_true',help='⑤ 推 六版控制律（关掉俯仰前馈，其余同 v5）；protocol results/w7_2p4c_0deg/t5_v6/')
PARSER.add_argument('--t5-v6-output',default=None)
PARSER.add_argument('--t5-v7',action='store_true',help='⑤ 推 七版控制律（接触点下移 12 mm + 楔入闸下移）；protocol results/w7_2p4c_0deg/t5_v7/')
PARSER.add_argument('--t5-v7-output',default=None)
PARSER.add_argument('--w7-2p4c-collect-flight',action='store_true',help='2.4c rev4 flight-hold DAgger collection (P-feedback hold expert)')
PARSER.add_argument('--w7-2p4c-collect-seed',type=int,default=5351)
PARSER.add_argument('--w7-2p4c-collect-output',default=None)
PARSER.add_argument('--w7-2p4c-collect-dist',choices=['none','wind','payload','act'],default='none')
PARSER.add_argument('--w7-2p4c-collect-level',type=float,default=None)
PARSER.add_argument('--w7-2p4c-hold-pose',default=None,help='comma-separated 6 joint hold pose override')
PARSER.add_argument('--w7-ff-mode',choices=['manual','none','graph'],default='manual',
    help='表1三臂前馈：manual=默认 CoM 反矩；none=无前馈；graph=无手工 CoM + 图耦合 CoM 前馈（附加行）')
PARSER.add_argument('--w7-ff-edges',default=None,help='graph 臂的 graph_ff_edges.npz 路径')
PARSER.add_argument('--w7-ff-gain',type=float,default=1.0,help='graph 臂 u_ff 标量增益（诊断用，默认 1.0）')
PARSER.add_argument('--r3-udp-addr',default='',help='阶段3只读状态流目标 host:port（如 127.0.0.1:47800；空=关闭；只发不收，不写回控制）')
PARSER.add_argument('--r3-udp-hz',type=float,default=30.0,help='只读状态流广播频率 Hz（默认 30）')
PARSER.add_argument('--r3-state-log',default='',help='阶段3配对一致性：把每次发布的 Isaac 侧快照 + 独立读的 payload 真值写 JSONL（只写文件，不参与控制）')
PARSER.add_argument('--gripper-calibrate',action='store_true')
PARSER.add_argument('--hover-arm-test',action='store_true')
PARSER.add_argument('--physical-grasp',action='store_true')
PARSER.add_argument('--grasp-control',choices=['rigid','compliant'],default='compliant')
PARSER.add_argument('--grip-force-test',action='store_true')
PARSER.add_argument('--grip-adaptive',action='store_true',help='bounded slip feedback using simulated relative object/tool pose')
PARSER.add_argument('--grasp-mass',type=float,default=.02)
PARSER.add_argument('--grasp-size',type=float,default=.03)
PARSER.add_argument('--grasp-friction',type=float,default=.8)
PARSER.add_argument('--grasp-pair-friction',action='store_true')
PARSER.add_argument('--grasp-seed',type=int,default=1106)
PARSER.add_argument('--grasp-jitter',type=float,default=0.)
# 0° 力矩余量修复（2026-11-08）：两个策略旋钮，默认值 = 原先的硬编码值，
# 默认下行为与 grasp_1p7.py 61FCB47B 逐字等价（靠 results/r5_axis_torque_fix 步 E 的 npz SHA 证明）。
PARSER.add_argument('--grasp-close',type=float,default=.9,help='1.7 夹持闭合量（默认 0.9，原硬编码值）')
PARSER.add_argument('--grip-center-depth',type=float,default=.08,help='1.7 GRIP_CENTER 深度 m（默认 0.08，原硬编码值）')
PARSER.add_argument('--grasp-output',default=None)
PARSER.add_argument('--grasp-arm-motion',type=int,default=0,help='pre-contact motion family: 0 baseline, 1..3 multisine')
PARSER.add_argument('--grasp-causal-motion',choices=['off','causal','shuffled'],default='off')
PARSER.add_argument('--tool-tracking',choices=['legacy','geometry','geometry_velocity','base_replay'],default='legacy')
PARSER.add_argument('--tool-replay-path',default=None)
PARSER.add_argument('--matched-causal',action='store_true')
PARSER.add_argument('--separated-causal',action='store_true')
PARSER.add_argument('--world-model-demo',action='store_true')
PARSER.add_argument('--static-acceptance',action='store_true')
PARSER.add_argument('--static-acceptance-multi',action='store_true',help='0.1 dual-config hover acceptance (baseline010 or unsat_yaw010)')
PARSER.add_argument('--health-corpus',action='store_true')
PARSER.add_argument('--health-view-v3',action='store_true',help='use the V3 acceptance panel (self-calibrated primary + V2 frozen controls)')
PARSER.add_argument('--wm-pipeline-view',default=None,help='show the world-model pipeline panel for this output dir (no collection)')
PARSER.add_argument('--health-seeds',default='2306,2307,2308')
PARSER.add_argument('--health-excitation-scale',type=float,default=1.)
PARSER.add_argument('--health-healthy-only',action='store_true')
PARSER.add_argument('--corrector-evaluate',default=None,help='frozen separated-intervention action corrector folder')
PARSER.add_argument('--follower-asset',default=None)
PARSER.add_argument('--causal-e1',action='store_true')
PARSER.add_argument('--causal-configs',type=int,default=50)
PARSER.add_argument('--causal-output',default=None)
PARSER.add_argument('--causal-signed',action='store_true')
PARSER.add_argument('--causal-seed',type=int,default=1106)
PARSER.add_argument('--causal-long-horizon',type=int,default=0)
PARSER.add_argument('--causal-dose',type=float,default=0.05,help='joint command step dose [rad] (0.05=温和语料, 0.20=压力语料)')
PARSER.add_argument('--causal-trajectory-test',action='store_true')
PARSER.add_argument('--causal-e2-view',default=None,help='frozen E2 model analysis folder for fresh GUI validation')
PARSER.add_argument('--causal-wrist-center',type=float,default=None)
PARSER.add_argument('--causal-calibration-only',action='store_true')
PARSER.add_argument('--azimuth-state',action='store_true')
PARSER.add_argument('--thrust-audit',action='store_true')
PARSER.add_argument('--thrust-model',choices=['baseline010','candidate013_same_channels','unsat_yaw010','sat_forced'],default='baseline010')
PARSER.add_argument('--legacy-gripper',action='store_true')
PARSER.add_argument('--autopatrol',action='store_true')
PARSER.add_argument('--inspection', type=str, default=None, help='enable campus RGB-D inspection; output directory')
PARSER.add_argument('--vehicle-shots', default=None,
                    help='directory for third-person whole-airframe shots during inspection')
PARSER.add_argument('--inspection-handoff-demo', action='store_true',
                    help='exercise the inspection handoff with scripted manual input')
PARSER.add_argument('--inspection-keyboard-checkpoint', action='store_true',
                    help='hold at an open waypoint until a physical keyboard takeover')
PARSER.add_argument('--patrol-speed',type=float,default=8.)
PARSER.add_argument('--playback-rate',type=float,default=1.)
PARSER.add_argument('--viewport-camera', default=None,
                    help='把 Isaac 视口锁在该 USD 相机 prim 上（如 /World/Cameras/CampusView），'
                         '同时停用跟随相机；用于出与 Unity 同机位的对比图')


_VIEWCAM = {'ok': False, 'warned': False}

# /World/Cameras/CampusView 的实测数值（usd_camera_dump.py 读出，位置误差 0.0000 m）：
# eye 与 Unity campus 档 eye=(339.7,59.8,209.4) 换算后完全一致。
# target = eye + fwd*100，fwd=(-0.345,-0.920,-0.184)。
_CAMPUS_VIEW = {'eye': [160.10, -332.35, 59.80],
                'target': [125.60, -424.35, 41.40],
                'focal': 25.62, 'hap': 36.0, 'vap': 20.25}


def _lock_viewport_camera(path):
    """把视口相机摆到 CampusView 的机位与成像参数。

    三个坑都在本机实测踩过，写在这里免得下次再踩：
    1. `viewport.camera_path = <prim>` 会打印成功但画面不动；
    2. Isaac 加载 USD 时把 /World 挂到了 /World/Campus 下，所以文件里的
       /World/Cameras/CampusView 在 stage 里实际是 /World/Campus/Cameras/CampusView；
    3. ViewportManager 只在主流程的局部作用域里 import 过，模块级函数里要自己 import。
    读不到 prim 时退回实测常数（该常数与 Unity campus 档 eye 换算后完全一致）。
    """
    if _VIEWCAM['ok']:
        return
    try:
        import omni.usd
        from pxr import UsdGeom, Usd, Gf
        from isaacsim.core.rendering_manager import ViewportManager

        stage = omni.usd.get_context().get_stage()
        prim = stage.GetPrimAtPath(path)
        resolved = path
        if not prim.IsValid() and path.startswith('/World'):
            candidate = '/World/Campus' + path[len('/World'):]
            probe = stage.GetPrimAtPath(candidate)
            if probe.IsValid():
                prim, resolved = probe, candidate

        eye = list(_CAMPUS_VIEW['eye'])
        target = list(_CAMPUS_VIEW['target'])
        focal, hap, vap = (_CAMPUS_VIEW['focal'], _CAMPUS_VIEW['hap'], _CAMPUS_VIEW['vap'])
        if prim.IsValid():
            camera = UsdGeom.Camera(prim)
            matrix = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
            eye = [float(v) for v in matrix.ExtractTranslation()]
            fwd = matrix.ExtractRotation().TransformDir(Gf.Vec3d(0.0, 0.0, -1.0))
            target = [float(e + float(d) * 100.0) for e, d in zip(eye, fwd)]
            focal = float(camera.GetFocalLengthAttr().Get())
            hap = float(camera.GetHorizontalApertureAttr().Get())
            vap = float(camera.GetVerticalApertureAttr().Get())

        persp_prim = stage.GetPrimAtPath('/OmniverseKit_Persp')
        if persp_prim.IsValid():
            persp = UsdGeom.Camera(persp_prim)
            persp.GetFocalLengthAttr().Set(focal)
            persp.GetHorizontalApertureAttr().Set(hap)
            persp.GetVerticalApertureAttr().Set(vap)
        ViewportManager.set_camera_view('/OmniverseKit_Persp', eye=eye, target=target)
        _VIEWCAM['ok'] = True
        log('[R3View] viewport <- %s eye=(%.2f,%.2f,%.2f) target=(%.2f,%.2f,%.2f) focal=%.2f hap=%.2f'
            % (resolved, eye[0], eye[1], eye[2], target[0], target[1], target[2], focal, hap))
    except Exception as exc:
        if not _VIEWCAM['warned']:
            _VIEWCAM['warned'] = True
            log('[R3View] viewport camera apply failed: %r' % (exc,))
PARSER.add_argument('--manual-flight',action='store_true',
    help='manual UAV setpoint input layer (keyboard / XInput pad); writes flight.ref only, controller untouched')
PARSER.add_argument('--manual-speed',type=float,default=0.30,help='manual horizontal command speed m/s')
PARSER.add_argument('--manual-vspeed',type=float,default=0.25,help='manual vertical command speed m/s')
PARSER.add_argument('--manual-xy-limit',type=float,default=0.80,help='manual horizontal offset limit around home m')
PARSER.add_argument('--manual-z-range',default='0.80,1.80',help='manual absolute altitude range m, min,max')
PARSER.add_argument('--manual-pad',action='store_true',help='also poll XInput gamepad (keyboard always works)')
PARSER.add_argument('--manual-trace',default=None,help='npz path for manual flight trace')
PARSER.add_argument('--manual-demo',action='store_true',
    help='scripted smoke demo through the same manual input API (requires --manual-flight)')
# >>> R3-YAW FOLLOW-ARG BEGIN（1B；默认关闭 = 旧行为）
PARSER.add_argument('--yaw-follow',action='store_true',
    help='1B: enable yaw tracking (Q/E and HMI yaw_ref actually rotate the body); default OFF = legacy yaw-locked behaviour')
# >>> R3-YAW FOLLOW-STEPTEST-ARG BEGIN（1B 组①：脚本直给 yaw_rate_cmd，不依赖 HMI/manual）
PARSER.add_argument('--yaw-step-test',action='store_true',
    help='1B group1: scripted yaw_rate_cmd step (30 deg/s at t=0.5..6.0s), requires --yaw-follow')
PARSER.add_argument('--yaw-step-trace',default=None,help='JSONL path for the raw yaw step trace')
PARSER.add_argument('--yaw-kp',type=float,default=2.5,
    help='1B gain tuning: yaw stiffness kp (default 2.5 = legacy, byte-identical); see GAIN_TUNING_PREREG.md')
# <<< R3-YAW FOLLOW-STEPTEST-ARG END
# <<< R3-YAW FOLLOW-ARG END
# >>> R3-HMI BLOCK-ARGS BEGIN（阶段A v2；删除本块可逐字节还原 B2EAFDDF…）
PARSER.add_argument('--r3-hmi',action='store_true',
    help='stage-A v2 control-intent channel (UDP 47801, Unity keyboard -> writes flight.ref only); default OFF')
PARSER.add_argument('--r3-hmi-port',type=int,default=47801,help='R3-HMI listen port (default 47801)')
PARSER.add_argument('--r3-hmi-host',default='127.0.0.1',help='R3-HMI listen host (default loopback)')
PARSER.add_argument('--r3-hmi-log',default=None,help='receiver audit JSONL path')
PARSER.add_argument('--r3-hmi-trace',default=None,help='per-frame ref-vs-measured trace JSONL path')
# <<< R3-HMI BLOCK-ARGS END
ARGS = PARSER.parse_args()
if ARGS.grasp_mass<=0 or ARGS.grasp_size<=0 or ARGS.grasp_friction<0 or ARGS.grasp_jitter<0:
    PARSER.error('Grasp mass/size must be positive; friction/jitter must be nonnegative')
if ARGS.grip_adaptive and (not ARGS.physical_grasp or ARGS.grasp_control!='compliant'):
    PARSER.error('--grip-adaptive requires --physical-grasp with compliant control')
if ARGS.manual_demo and not ARGS.manual_flight:
    PARSER.error('--manual-demo requires --manual-flight')
if ARGS.inspection and not ARGS.campus_usd:
    PARSER.error('--inspection requires --campus-usd')
if ARGS.inspection_handoff_demo and not (ARGS.inspection and ARGS.manual_flight):
    PARSER.error('--inspection-handoff-demo requires --inspection and --manual-flight')
if ARGS.inspection_keyboard_checkpoint and (ARGS.headless or ARGS.inspection_handoff_demo
                                           or not (ARGS.inspection and ARGS.manual_flight)):
    PARSER.error('--inspection-keyboard-checkpoint requires visible inspection and manual flight')
if ARGS.manual_flight and (ARGS.mpc_arm != 'baseline' or ARGS.com_ff_mode != 'manual'):
    PARSER.error('--manual-flight 仅支持默认 FlightController（--mpc-arm baseline --com-ff-mode manual）')
if ARGS.manual_flight:
    if len(ARGS.manual_z_range.split(',')) != 2:
        PARSER.error('--manual-z-range must be min,max')
    if ARGS.manual_speed <= 0 or ARGS.manual_vspeed <= 0 or ARGS.manual_xy_limit <= 0:
        PARSER.error('--manual-speed/--manual-vspeed/--manual-xy-limit must be positive')

APP = SimulationApp({"headless": ARGS.headless, "width": 1600, "height": 920})

import numpy as np
import torch

from teleop_sources import (
    JOINT_NAMES,
    LeaderSample,
    ReplayLeaderSource,
    SerialLeaderSource,
    SerialLeaderUnavailable,
    SimFollowerSink,
    SimLeaderSource,
    m1_replay_trajectory,
)
from manual_flight import ManualFlightInput, XInputPad


BASE = r"C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat"
PROJECT = os.path.dirname(os.path.abspath(__file__))
# 2026-11-08 默认资产变更（用户要求）：兜底从原始基座资产（自带侧向安装，实测 +Y ≈ 90°）
# 改为 0° 候选资产（夹爪真轴与机体 +X 夹角 0.000402°）。此前不带 --follower-asset 的运行
# 一律退回 90° 口径（t6「抗风 0/6」假结果即由此产生，已作废）。
# 冻结快照（results/**/source/**、results/**/gui_source/**）与历史 run_w7_2p4c_* 不动；
# 要复现 90° 必须显式传 90° 资产路径。
FOLLOWER_ASSET = ARGS.follower_asset or os.path.join(
    PROJECT, "assets", "mounted_arl_so101_down_axis_x_candidate.usda")
# assets/so101_new_calib.usd is a directory; its composed top-level file has no
# driveable revolute joints.  This flattened derivative contains all six joints.
LEADER_ASSET = os.path.join(BASE, "assets", "so101_new_calib_flat.usda")


def _asset_evidence_line() -> str:
    """起跑即打印解析后的从臂资产路径 + 真 SHA（不靠 regime 静态标签）。"""
    p = FOLLOWER_ASSET
    try:
        import hashlib
        h = hashlib.sha256(open(p, "rb").read()).hexdigest()
    except Exception as exc:                      # noqa: BLE001
        h = "UNAVAILABLE(%s)" % exc
    tag = "axis_x(0deg)" if "axis_x" in os.path.basename(p) else "other"
    return "[asset] follower=%s sha256=%s kind=%s explicit=%s" % (
        p, h, tag, bool(ARGS.follower_asset))


if __name__ == "__main__":
    print(_asset_evidence_line(), flush=True)

# 2026-11-05: SO-ARM101 主臂端部应为"手柄"（Handle_SO101 打印件），不是夹爪。
# 调研：Seeed SO-ARM 套件主臂=人握示教臂（黑色）；从臂端部才是夹爪。
# Handle_SO101.stl 本地就有（TheRobotStudio/SO-ARM100 仓库资产）。
HANDLE_STL = os.path.join(BASE, "assets", "SO-ARM100", "Simulation", "SO101",
                          "assets", "Handle_SO101.stl")


def install_leader_handle(stage, leader_prim_path: str) -> None:
    """把 Handle_SO101.stl 装到主臂手腕：隐藏夹爪视觉，挂上手柄网格。"""
    import struct
    from pxr import UsdGeom, UsdShade, Sdf, Gf, Vt

    data = open(HANDLE_STL, "rb").read()
    n = struct.unpack_from("<I", data, 80)[0]
    off = 84
    pts = []
    for _ in range(n):
        off += 12
        for _k in range(3):
            x, y, z = struct.unpack_from("<fff", data, off)
            pts.append((x, y, z))
            off += 12
        off += 2

    # 找到主臂里的 gripper_link 刚体（手柄挂在它上面），并隐藏夹爪子树
    # 注意：夹爪网格在引用层里（flat 资产无 Mesh prim），所以要隐藏整个 Xform 子树，
    # 不可见性会继承给引用进来的网格。
    gripper_prim = None
    hidden = 0
    for p in stage.Traverse():
        s = str(p.GetPath())
        if not s.startswith(leader_prim_path):
            continue
        if s.endswith("/gripper_link") and p.GetTypeName() == "Xform":
            gripper_prim = p
        if s.endswith("/moving_jaw_so101_v1_link") or s.endswith("/wrist_roll_follower_so101_v1"):
            UsdGeom.Imageable(p).MakeInvisible()
            hidden += 1
    if gripper_prim is None:
        log("install_leader_handle: 未找到 gripper 刚体，手柄未安装")
        return

    mesh = UsdGeom.Mesh.Define(stage, gripper_prim.GetPath().AppendChild("HandleVisual"))
    mesh.CreatePointsAttr(Vt.Vec3fArray([Gf.Vec3f(*p) for p in pts]))
    mesh.CreateFaceVertexCountsAttr([3] * n)
    mesh.CreateFaceVertexIndicesAttr(list(range(3 * n)))
    mesh.CreateDoubleSidedAttr(True)
    # 主臂是黑色的；给手柄深色材质
    mat = UsdShade.Material.Define(stage, leader_prim_path + "/HandleMat")
    sh = UsdShade.Shader.Define(stage, leader_prim_path + "/HandleMat/Surface")
    sh.CreateIdAttr("UsdPreviewSurface")
    sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0.16, 0.16, 0.18))
    sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.7)
    mat.CreateSurfaceOutput().ConnectToSource(
        sh.CreateOutput("surface", Sdf.ValueTypeNames.Token))
    UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(mat)
    log(f"install_leader_handle: 手柄 %d 三角面已装到 %s，隐藏夹爪视觉 %d 个"
        % (n, gripper_prim.GetPath(), hidden))
LOG_PATH = os.path.join(BASE, "teleop_m1.log")

DT = 1.0 / 60.0
HOVER_Z = 1.30
MASS_EXPECTED = 1.872
GRAVITY = 9.81

KP_P, KI_P, KP_V, VCLAMP = 0.6, 0.3, 2.0, 0.4
KPA, KDA, KPY = 10.0, 3.5, 1.2
MAX_TILT = 0.20


def log(message: str) -> None:
    line = f"[{time.strftime('%H:%M:%S')}] {message}"
    print(line, flush=True)
    with open(LOG_PATH, "a", encoding="utf-8") as stream:
        stream.write(line + "\n")
    if '自主巡飞' in message or '自主模式' in message:
        with open(os.path.join(BASE,'campus_patrol.log'),'a',encoding='utf-8') as stream:
            stream.write(line+'\n')


def q2e(q: torch.Tensor) -> torch.Tensor:
    x, y, z, w = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
    return torch.stack(
        (
            torch.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
            torch.asin(torch.clamp(2 * (w * y - z * x), -1, 1)),
            torch.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)),
        ),
        dim=1,
    )


def qmul(a: torch.Tensor, b: torch.Tensor) -> torch.Tensor:
    w1, v1 = a[:, 3], a[:, :3]
    w2, v2 = b[:, 3], b[:, :3]
    vector = w1.unsqueeze(1) * v2 + w2.unsqueeze(1) * v1 + torch.cross(v1, v2, dim=1)
    return torch.cat((vector, (w1 * w2 - (v1 * v2).sum(1)).unsqueeze(1)), dim=1)


def e2q(roll: torch.Tensor, pitch: torch.Tensor, yaw: torch.Tensor) -> torch.Tensor:
    cr, sr = torch.cos(roll / 2), torch.sin(roll / 2)
    cp, sp = torch.cos(pitch / 2), torch.sin(pitch / 2)
    cy, sy = torch.cos(yaw / 2), torch.sin(yaw / 2)
    return qmul(
        qmul(
            torch.stack((torch.zeros_like(sy), torch.zeros_like(sy), sy, cy), dim=1),
            torch.stack((torch.zeros_like(sp), sp, torch.zeros_like(sp), cp), dim=1),
        ),
        torch.stack((sr, torch.zeros_like(sr), torch.zeros_like(sr), cr), dim=1),
    )


def rotation_matrix(q: torch.Tensor) -> torch.Tensor:
    x, y, z, w = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
    return torch.stack(
        (
            torch.stack((1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)), dim=1),
            torch.stack((2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)), dim=1),
            torch.stack((2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)), dim=1),
        ),
        dim=1,
    )


def world_to_body(q: torch.Tensor, vector: torch.Tensor) -> torch.Tensor:
    return (rotation_matrix(q).transpose(1, 2) @ vector.unsqueeze(-1)).squeeze(-1)


# >>> R3-YAW FOLLOW-CONST BEGIN（1B 限幅，protocol §4 写死）
YAW_RATE_MAX = 30.0     # deg/s
YAW_ACC_MAX = 120.0     # deg/s^2
YAW_NET_WARN = 2.0      # N*m，**净** yaw 力矩告警阈值（provisional，仅诊断、不作门）


def _wrap_pi(angle):
    """把角度折到 (-pi, pi]。"""
    return math.atan2(math.sin(angle), math.cos(angle))
# <<< R3-YAW FOLLOW-CONST END
class FlightController:
    """The validated grasp_v3 cascade with CoM feed-forward and safe allocator."""

    def __init__(self, robot) -> None:
        self.robot = robot
        self.mass = float(np.asarray(robot.root_view.get_masses().numpy()).reshape(-1).sum())
        self.ref = np.asarray((0.0, 0.0, HOVER_Z), dtype=np.float64)
        self.ref_velocity = np.zeros(3)
        self.grip_slip_observer = None
        self.zi = 0.0
        self.xi_x = 0.0
        self.xi_y = 0.0
        self.env0 = torch.tensor((0,))
        self.coll_min = 0.70 * self.mass * GRAVITY
        self.saturated = False
        self.last_scale = 1.0
        self.last_torque_norm = 0.0
        self.last_comxy = 0.0
        self.last_delta_peak = 0.0
        self.last_yaw = 0.0
        self.last_wz = 0.0
        self.filtered_rate = None
        self.telemetry = []
        self.velocity_limit = VCLAMP
        # >>> R3-YAW FOLLOW-STATE BEGIN（1B；关闭时不参与任何计算）
        self.yaw_des = 0.0          # rad，目标 yaw
        self.yaw_rate_des = 0.0     # deg/s，限幅后的 yaw 角速度
        self.yaw_rate_cmd = 0.0     # deg/s，上游每帧写入（manual 或 HMI）
        self.yaw_inhibit = False    # 急停锁存 / 断流：冻结 yaw_des 在实测
        self.yaw_init_done = False  # 首个"姿态有效且命令非零"帧才冻结 yaw_des
        self.yaw_dbg = 0           # 诊断计数（仅 --yaw-follow 时打印）
        # <<< R3-YAW FOLLOW-STATE END

        from thrust_models import get_model
        self.thrust_model=get_model(ARGS.thrust_model)
        self.allocation = torch.tensor(self.thrust_model['allocation'],dtype=torch.float32)
        self.allocation_pinv = torch.linalg.pinv(self.allocation[1:, :])

    # >>> R3-YAW FOLLOW-STEP BEGIN（1B；关闭时直接 return，不触碰任何状态）
    def step_yaw(self, dt):
        """积分 yaw_des。限幅写死 30 deg/s、120 deg/s^2（protocol §4）。"""
        if not ARGS.yaw_follow:
            return
        # 初始化语义（protocol §4.1）：在「姿态有效」且「命令首次非零」同时成立之前，
        # yaw_des 每帧跟随实测 yaw、不积分。首帧 root_quat_w 可能是单位四元数（spawn 未完成），
        # 此时 q2e 的 yaw=0，若直接拿来冻结就会把机体往 0° 拉（组① 首跑即如此）。
        _q_cur = self.robot.data.root_quat_w.torch
        _yaw_now = float(q2e(_q_cur)[0, 2])
        # 就绪判据用**离地高度**，不用"是否单位四元数"：平飞时 yaw≈0、qw≈1，
        # |qw|<0.9999 恒为假，init 永远触发不了（g1_step_d 实锤：init=False、turn=0.00°）。
        _pose_ok = float(self.robot.data.root_pos_w.torch[0, 2]) > 0.5
        _cmd = float(self.yaw_rate_cmd)
        if not self.yaw_init_done:
            if not (_pose_ok and abs(_cmd) > 1e-9):
                self.yaw_des = _yaw_now
                self.yaw_rate_des = 0.0
                self.yaw_dbg += 1
                if self.yaw_dbg % 60 == 0:
                    log('[R3YawDbg] wait-init pose_ok=%s qw=%.4f yaw=%.2fdeg cmd=%.2f'
                        % (_pose_ok, float(_q_cur[0, 3]), math.degrees(_yaw_now), _cmd))
                return
            self.yaw_des = _yaw_now
            self.yaw_rate_des = 0.0
            self.yaw_init_done = True
            log('[R3YawDbg] init yaw_des=%.2fdeg (pose_ok=%s cmd=%.2f)'
                % (math.degrees(_yaw_now), _pose_ok, _cmd))
        target = 0.0 if self.yaw_inhibit else _cmd
        target = max(-YAW_RATE_MAX, min(YAW_RATE_MAX, target))
        delta = target - self.yaw_rate_des
        lim = YAW_ACC_MAX * dt
        self.yaw_rate_des += max(-lim, min(lim, delta))
        self.yaw_rate_des = max(-YAW_RATE_MAX, min(YAW_RATE_MAX, self.yaw_rate_des))
        if self.yaw_inhibit:
            # 冻结在实测 yaw：不归零（归零等于急停后自己甩 180°），也不前进
            self.yaw_rate_des = 0.0
            self.yaw_des = _yaw_now
        else:
            self.yaw_des = _wrap_pi(self.yaw_des + math.radians(self.yaw_rate_des) * dt)
    # <<< R3-YAW FOLLOW-STEP END
    def apply(self) -> tuple[float, float, float]:
        r = self.robot
        # >>> R3-YAW FOLLOW-HOOK BEGIN（1B；关闭时 step_yaw 立即 return）
        self.step_yaw(DT)
        # <<< R3-YAW FOLLOW-HOOK END
        pos = r.data.root_pos_w.torch
        quat = r.data.root_quat_w.torch
        velocity = r.data.root_lin_vel_w.torch
        angular = r.data.root_ang_vel_w.torch
        euler = q2e(quat)

        z_error = float(self.ref[2]) - float(pos[0, 2])
        self.zi = float(np.clip(self.zi + z_error * DT, -0.3, 0.3))
        z_rate_desired = float(np.clip(2.5 * z_error - 0.6 * float(velocity[0, 2]), -1.0, 1.0))
        self.xi_x = float(np.clip(self.xi_x + (self.ref[0] - float(pos[0, 0])) * DT, -0.6, 0.6))
        self.xi_y = float(np.clip(self.xi_y + (self.ref[1] - float(pos[0, 1])) * DT, -0.6, 0.6))
        vx = (KP_P * (self.ref[0] - pos[:, 0]) + KI_P * self.xi_x).clamp(-self.velocity_limit, self.velocity_limit)
        vy = (KP_P * (self.ref[1] - pos[:, 1]) + KI_P * self.xi_y).clamp(-self.velocity_limit, self.velocity_limit)
        if ARGS.tool_tracking=='geometry_velocity':
            vx=(vx+float(self.ref_velocity[0])).clamp(-self.velocity_limit,self.velocity_limit)
            vy=(vy+float(self.ref_velocity[1])).clamp(-self.velocity_limit,self.velocity_limit)
        roll_desired = (-KP_V * (vy - velocity[:, 1])).clamp(-MAX_TILT, MAX_TILT)
        pitch_desired = (KP_V * (vx - velocity[:, 0])).clamp(-MAX_TILT, MAX_TILT)
        collective = (
            self.mass * GRAVITY + 2.0 * (z_rate_desired - velocity[:, 2]) + 1.5 * self.zi
        ).clamp(self.coll_min, 30.0)
        if ARGS.hover_controller in ('v2','v3'):
            from hover_ctrl_v2 import collective_force
            reference_velocity=float(self.ref_velocity[2]) if ARGS.hover_controller=='v3' else 0.
            collective = torch.tensor([collective_force(self.mass,z_error,float(velocity[0,2]),self.zi,reference_velocity)],
                                      dtype=torch.float32).clamp(self.coll_min,30.)

        angular_body = world_to_body(quat, angular)
        raw_angular_body = angular_body.clone()
        if ARGS.rate_filter_hz > 0.0:
            alpha = 1.0 - math.exp(-2.0 * math.pi * ARGS.rate_filter_hz * DT)
            if self.filtered_rate is None:
                self.filtered_rate = angular_body.clone()
            self.filtered_rate += alpha * (angular_body - self.filtered_rate)
            angular_body = self.filtered_rate
        desired_quat = e2q(roll_desired, pitch_desired, 0.0 * euler[:, 2])
        # >>> R3-YAW FOLLOW-QUAT BEGIN（纯插入：关闭时整块不执行，原行一字未动）
        if ARGS.yaw_follow:
            desired_quat = e2q(roll_desired, pitch_desired,
                               torch.full_like(euler[:, 2], self.yaw_des))
        # <<< R3-YAW FOLLOW-QUAT END
        inverse_quat = torch.cat((-quat[:, :3], quat[:, 3:]), dim=1)
        error_quat = qmul(inverse_quat, desired_quat)
        torque = torch.stack(
            (
                KPA * 2 * error_quat[:, 0] - KDA * angular_body[:, 0],
                KPA * 2 * error_quat[:, 1] - KDA * angular_body[:, 1],
                KPY * (-2.5 * euler[:, 2] - angular_body[:, 2]),
            ),
            dim=1,
        )
        # >>> R3-YAW FOLLOW-TORQUE BEGIN（纯插入：关闭时不执行；上一行旧式一字未动）
        # 旧式 T_old = KPY*(-2.5*yaw - w)；目标 T_new = KPY*(2.5*(yaw_des-yaw) - w)。
        # 故修正量 = KPY*2.5*yaw_des —— 一项就够，不需要 wrap/回代。
        # 早前写成 KPY*(-2.5*wrap(yaw_des-yaw) + 2.5*yaw) 是错的：展开后等于
        # KPY*(2.5*yaw - 2.5*yaw_des + 2.5*yaw)，对 yaw 构成正反馈，
        # 一开 --yaw-follow 机体就翻倒（三轮 ① 实测 roll/pitch=-90°、推力饱和、未起飞）。
        if ARGS.yaw_follow:
            # kp=2.5 时第二项恒为 0，与旧版逐字等价（GAIN_TUNING_PREREG §2）。
            torque = torch.stack((torque[:, 0], torque[:, 1],
                                  torque[:, 2]
                                  + KPY * 2.5 * self.yaw_des
                                  + KPY * (float(ARGS.yaw_kp) - 2.5)
                                  * (self.yaw_des - euler[:, 2])), dim=1)
            self.yaw_dbg += 1
            if self.yaw_dbg % 60 == 0:
                # 报**净** yaw 力矩，不再报前馈项 KPY*2.5*yaw_des：
                # 后者是抵消旧式回零弹簧的常值偏置（航向 164.5° 时必然 8.61 N·m），
                # 拿它当告警会与任何固定阈值冲突（g1_step_e 的 14 次 CORR_OVER_LIMIT 即此）。
                _yaw_net = float(KPY * (float(ARGS.yaw_kp) * (self.yaw_des - float(euler[0, 2]))
                                        - float(angular_body[0, 2])))
                log('[R3YawDbg] err=%.3fdeg yaw_des=%.2f yaw=%.2f yaw_net=%.4f '
                    'yaw_net_norm=%.4f init=%s%s'
                    % (math.degrees(_wrap_pi(self.yaw_des - float(euler[0, 2]))),
                       math.degrees(self.yaw_des), math.degrees(float(euler[0, 2])),
                       _yaw_net, abs(_yaw_net), self.yaw_init_done,
                       '' if abs(_yaw_net) <= YAW_NET_WARN else ' *** YAW_NET_OVER_LIMIT ***'))
        # <<< R3-YAW FOLLOW-TORQUE END

        body_mass = r.data.body_mass.torch[0]
        body_com = r.data.body_com_pos_w.torch[0]
        com_world = (body_com * body_mass.unsqueeze(1)).sum(0) / body_mass.sum()
        com_body = (
            rotation_matrix(quat).transpose(1, 2) @ (com_world - pos[0]).view(1, 3, 1)
        ).squeeze(-1)
        force_body = torch.stack((torch.zeros_like(collective), torch.zeros_like(collective), collective), dim=1)
        self.last_velocity_command = (z_rate_desired, 0.0)
        self.last_collective = float(collective[0])
        self.last_com = com_body[0].detach().cpu().numpy().copy()
        torque = torque + torch.linalg.cross(com_body, force_body, dim=-1)

        delta = (self.allocation_pinv @ torque.T).T
        delta = delta - delta.mean(dim=1, keepdim=True)
        # 2026-11-05 诊断量（定位 scale≈0.62 的静悬饱和来源）
        self.last_torque_norm = float(torque.norm())
        self.last_comxy = float(com_body[0, :2].norm())
        self.last_delta_peak = float(delta.abs().max())
        self.last_yaw = float(euler[0, 2])
        self.last_wz = float(angular_body[0, 2])
        base = collective.unsqueeze(1) / 4.0
        infinity = torch.full_like(delta, float("inf"))
        # This articulation receives a direct wrench, without a motor actuator.
        # Enforce the specified 0.1..10 N design bounds here, before composition.
        positive_scale = torch.where(delta > 1.0e-9, (10.0 - base) / delta, infinity)
        negative_scale = torch.where(delta < -1.0e-9, (base - 0.1) / (-delta), infinity)
        scale = torch.minimum(positive_scale.amin(dim=1), negative_scale.amin(dim=1)).clamp(0.0, 1.0)
        motor = base + scale.unsqueeze(1) * delta
        wrench = (self.allocation @ motor.T).T
        force = torch.stack((torch.zeros_like(wrench[:, 0]), torch.zeros_like(wrench[:, 0]), wrench[:, 0]), dim=1)
        applied_torque = torch.stack((wrench[:, 1], wrench[:, 2], wrench[:, 3]), dim=1)
        r.permanent_wrench_composer.reset()
        r.permanent_wrench_composer.add_forces_and_torques_index(
            forces=force.view(1, 1, 3),
            torques=applied_torque.view(1, 1, 3),
            body_ids=(0,),
            env_ids=self.env0,
            is_global=False,
        )
        self.last_scale = float(scale[0])
        self.saturated = self.last_scale < 0.999
        self.telemetry.append(np.concatenate((
            pos[0].cpu().numpy(), euler[0].cpu().numpy(),
            raw_angular_body[0].cpu().numpy(), torque[0].cpu().numpy(),
            com_body[0].cpu().numpy(), motor[0].cpu().numpy(),
            np.asarray([self.last_scale, self.last_delta_peak]))))
        return float(collective[0]), self.last_scale, float(com_body.norm())


class M1Metrics:
    def __init__(self, initial_position: np.ndarray) -> None:
        self.initial_position = np.asarray(initial_position, dtype=np.float64)
        self.max_roll_deg = 0.0
        self.max_pitch_deg = 0.0
        self.max_drift_m = 0.0
        self.static_max_error = 0.0
        self.nan_seen = False
        self.saturation_frames = 0
        self.sine_leader: list[float] = []
        self.sine_follower: list[float] = []

    def update(self, elapsed: float, position, euler, leader_q, follower_q, saturated: bool) -> None:
        values = np.concatenate((position, euler, leader_q, follower_q))
        self.nan_seen = self.nan_seen or not np.all(np.isfinite(values))
        self.max_roll_deg = max(self.max_roll_deg, abs(math.degrees(float(euler[0]))))
        self.max_pitch_deg = max(self.max_pitch_deg, abs(math.degrees(float(euler[1]))))
        self.max_drift_m = max(self.max_drift_m, float(np.linalg.norm(position - self.initial_position)))
        self.saturation_frames += int(saturated)
        if 0.0 <= elapsed < 5.0:
            self.static_max_error = max(self.static_max_error, float(np.max(np.abs(follower_q - leader_q))))
        if 7.0 <= elapsed < 20.0:
            self.sine_leader.append(float(leader_q[0]))
            self.sine_follower.append(float(follower_q[0]))

    def phase_lag_ms(self) -> float:
        leader = np.asarray(self.sine_leader, dtype=np.float64)
        follower = np.asarray(self.sine_follower, dtype=np.float64)
        if leader.size < 30:
            return float("nan")
        leader -= leader.mean()
        follower -= follower.mean()
        best_lag = 0
        best_score = -float("inf")
        for lag in range(-12, 13):
            if lag >= 0:
                a, b = leader[: leader.size - lag or None], follower[lag:]
            else:
                a, b = leader[-lag:], follower[: follower.size + lag]
            score = float(np.dot(a, b)) if a.size else -float("inf")
            if score > best_score:
                best_score, best_lag = score, lag
        return abs(best_lag) * DT * 1000.0


def tensor_row(values: np.ndarray) -> torch.Tensor:
    return torch.as_tensor(values, dtype=torch.float32).view(1, 6)


def main() -> None:
    open(LOG_PATH, "a", encoding="utf-8").close()
    log("=== M1 同场景主从遥操作启动 ===")
    log(f"物理周期 DT={DT:.6f}s（固定 60Hz；未使用 rendering_dt）")
    log(f"地面主臂资产={LEADER_ASSET}")
    try:
        import warp as wp

        wp.init()
        import omni.ui as ui
        from leader_handle import install_leader_handle, update_trigger
        from teleop_gripper import GripperChannel
        from teleop_collect import EpisodeRecorder
        from isaaclab.actuators import ImplicitActuatorCfg
        from isaaclab.assets import ArticulationCfg, AssetBaseCfg, RigidObjectCfg
        from isaaclab.sensors import CameraCfg, ContactSensorCfg
        import isaaclab.sim as sim_utils
        from isaaclab.scene import InteractiveScene, InteractiveSceneCfg
        from isaaclab.sim import SimulationCfg, SimulationContext
        from isaaclab.sim.utils.stage import use_stage
        from isaaclab.utils import configclass
        import isaaclab_physx.assets.articulation.articulation as articulation_module

        articulation_module.Articulation._log_articulation_info = lambda self: None

        common_actuators = {
            "arm": ImplicitActuatorCfg(
                joint_names_expr=list(JOINT_NAMES[:5]),
                stiffness=400.0,
                damping=80.0,
                effort_limit=10.0,
                velocity_limit=10.0,
            ),
            "gripper": ImplicitActuatorCfg(
                joint_names_expr=("gripper",),
                stiffness=17.8,
                damping=0.6,
                effort_limit=10.0,
                velocity_limit=10.0,
            ),
        }
        compliant_grasp=ARGS.physical_grasp and ARGS.grasp_control=='compliant'
        follower_actuators=dict(common_actuators)
        if compliant_grasp:
            follower_actuators['gripper']=ImplicitActuatorCfg(
                joint_names_expr=('gripper',),stiffness=2.,damping=.08,
                effort_limit=.18 if ARGS.grip_adaptive else .12,velocity_limit=.3)

        follower_cfg = ArticulationCfg(
            prim_path="{ENV_REGEX_NS}/Follower",
            spawn=sim_utils.UsdFileCfg(usd_path=FOLLOWER_ASSET,
                                       activate_contact_sensors=bool(ARGS.inspection)),
            init_state=ArticulationCfg.InitialStateCfg(pos=(0.0, 0.0, HOVER_Z)),
            actuators=follower_actuators,
        )
        leader_cfg = ArticulationCfg(
            prim_path="{ENV_REGEX_NS}/Leader",
            spawn=sim_utils.UsdFileCfg(usd_path=LEADER_ASSET),
            init_state=ArticulationCfg.InitialStateCfg(pos=(0.0, 0.55, 0.0)),
            actuators=common_actuators,
        )

        payload_jitter=np.random.default_rng(ARGS.grasp_seed).uniform(-ARGS.grasp_jitter,ARGS.grasp_jitter,2)
        @configclass
        class TeleopSceneCfg(InteractiveSceneCfg):
            follower = follower_cfg
            leader = leader_cfg
            payload = RigidObjectCfg(
                prim_path='{ENV_REGEX_NS}/Payload',
                spawn=sim_utils.CuboidCfg(size=(ARGS.grasp_size,)*3,
                    activate_contact_sensors=True,
                    rigid_props=sim_utils.UsdPhysicsRigidBodyCfg(),
                    collision_props=sim_utils.UsdPhysicsCollisionCfg(),
                    mass_props=sim_utils.MassCfg(mass=ARGS.grasp_mass),
                    physics_material=sim_utils.RigidBodyMaterialCfg(static_friction=ARGS.grasp_friction,dynamic_friction=ARGS.grasp_friction),
                    visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(.95,.08,.04))),
                init_state=RigidObjectCfg.InitialStateCfg(
                    pos=(float(payload_jitter[0])+0.05 if ARGS.w7_2p4c_push else float(payload_jitter[0]),
                         2.+float(payload_jitter[1]),1.+ARGS.grasp_size/2+.001))) if ARGS.physical_grasp else None
            post = AssetBaseCfg(prim_path='/World/GraspPost',
                spawn=sim_utils.CuboidCfg(size=(.02,.02,1.),
                    rigid_props=sim_utils.UsdPhysicsRigidBodyCfg(kinematic_enabled=True),
                    collision_props=sim_utils.UsdPhysicsCollisionCfg()),
                init_state=AssetBaseCfg.InitialStateCfg(pos=(0.,2.,.5))) if ARGS.physical_grasp else None
            post2 = AssetBaseCfg(prim_path='/World/Post2',
                spawn=sim_utils.CuboidCfg(size=(.02,.02,1.),
                    rigid_props=sim_utils.UsdPhysicsRigidBodyCfg(kinematic_enabled=True),
                    collision_props=sim_utils.UsdPhysicsCollisionCfg()),
                init_state=AssetBaseCfg.InitialStateCfg(pos=(.6,2.,.5))) if ARGS.w7_2p4c_place else None
            push_beam = AssetBaseCfg(prim_path='/World/PushBeam',
                spawn=sim_utils.CuboidCfg(size=(.6,.06,1.),
                    rigid_props=sim_utils.UsdPhysicsRigidBodyCfg(kinematic_enabled=True),
                    collision_props=sim_utils.UsdPhysicsCollisionCfg()),
                init_state=AssetBaseCfg.InitialStateCfg(pos=(.3,2.,.5))) if ARGS.w7_2p4c_push else None
            grasp_fixed = ContactSensorCfg(prim_path='{ENV_REGEX_NS}/Follower/base_link/MountedArm/SO101/gripper',
                filter_prim_paths_expr=['{ENV_REGEX_NS}/Payload'],
                track_friction_forces=True) if ARGS.physical_grasp else None
            grasp_moving = ContactSensorCfg(prim_path='{ENV_REGEX_NS}/Follower/base_link/MountedArm/SO101/moving_jaw_so101_v1',
                filter_prim_paths_expr=['{ENV_REGEX_NS}/Payload'],
                track_friction_forces=True) if ARGS.physical_grasp else None
            body_contact = ContactSensorCfg(prim_path='{ENV_REGEX_NS}/Follower/base_link',
                update_period=0.0, history_length=1, debug_vis=False) if ARGS.inspection else None
            arm_contact = ContactSensorCfg(prim_path='{ENV_REGEX_NS}/Follower/base_link/MountedArm/SO101/gripper',
                update_period=0.0, history_length=1, debug_vis=False) if ARGS.inspection else None
            ground = AssetBaseCfg(
                prim_path="/World/Ground",
                collision_group=-1,
                spawn=sim_utils.GroundPlaneCfg(),
            )
            dome = AssetBaseCfg(
                prim_path="/World/Dome",
                spawn=sim_utils.DomeLightCfg(intensity=2500.0),
            )
            campus = AssetBaseCfg(
                prim_path="/World/Campus",
                spawn=sim_utils.UsdFileCfg(usd_path=ARGS.campus_usd),
            ) if ARGS.campus_usd else None
            inspection_camera = CameraCfg(
                prim_path='/World/InspectionCamera', width=320, height=240,
                data_types=['rgb', 'distance_to_image_plane'],
                spawn=sim_utils.PinholeCameraCfg(focal_length=18., clipping_range=(.05, 50.)),
            ) if ARGS.inspection else None

        simulation = SimulationContext(
            SimulationCfg(device="cpu", use_newton_actuators=False, dt=DT,
                          visualizer_cfgs=[])
        )
        with use_stage(simulation.stage):
            scene = InteractiveScene(TeleopSceneCfg(num_envs=1, env_spacing=6.0))
            # SO-ARM101 主臂端部 = 手柄（Handle_SO101），替换夹爪视觉。
            # 必须在 simulation/scene.reset() 之前做：reset 后改 prim 会注销
            # 物理张量视图里的碰撞形状（导致 get_masses 失败）。
            trigger_path = install_leader_handle(simulation.stage, "/World/envs/env_0/Leader")
            if ARGS.physical_grasp:
                from pxr import PhysxSchema
                for name in ('gripper','moving_jaw_so101_v1'):
                    prim=simulation.stage.GetPrimAtPath('/World/envs/env_0/Follower/base_link/MountedArm/SO101/'+name)
                    PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr(0.)
                if ARGS.grasp_pair_friction:
                    from grip_test_material import bind_pair_material
                    material_report=bind_pair_material(simulation.stage,ARGS.grasp_friction)
                    log('受控摩擦材质 '+str(material_report))
            log('T2基本几何把手已安装：长100mm 直径25mm 橙色扳机0–25deg；保留6个关节')
            simulation.reset()
            scene.reset()
            follower = scene["follower"]
            leader = scene["leader"]

        follower_ids = [follower.joint_names.index(name) for name in JOINT_NAMES]
        leader_ids = [leader.joint_names.index(name) for name in JOINT_NAMES]
        follower_limits = follower.data.soft_joint_pos_limits.torch[0, follower_ids].cpu().numpy()
        leader_limits = leader.data.soft_joint_pos_limits.torch[0, leader_ids].cpu().numpy()
        follower_home = follower.data.joint_pos.torch[0, follower_ids].cpu().numpy().copy()
        leader_home = leader.data.joint_pos.torch[0, leader_ids].cpu().numpy().copy()
        grip_limits = follower.data.joint_limits.torch[0, follower_ids[5]].cpu().numpy().copy()
        gripper_channel = GripperChannel(grip_limits,calibrated=not(ARGS.legacy_gripper or ARGS.gripper_calibrate))
        force_guard=None
        if compliant_grasp:
            from grip_compliance import GripCompliance
            force_guard=GripCompliance(grip_limits,DT,max_deflection=.09 if ARGS.grip_adaptive else .04)
        log('夹爪硬限位=%s rad；g=0/0.5/1映射=%s；开口定义=固定指局部y±4mm,z=-70至-75mm区域九截线最小净隙'
            %(grip_limits.tolist(),[gripper_channel.angle(g) for g in (0,.5,1)]))
        log(f"从臂关节顺序={list(JOINT_NAMES)}")
        log(f"从臂软限位(rad)={np.round(follower_limits, 3).tolist()}")
        log(f"主/从初始角(rad)={np.round(leader_home, 4).tolist()} / {np.round(follower_home, 4).tolist()}")
        log(f"总质量实测={float(np.asarray(follower.root_view.get_masses().numpy()).sum()):.3f}kg（期望 {MASS_EXPECTED:.3f}kg）")

        if ARGS.w5_payload_g > 0:
            from w5_domain_collect import apply_payload
            payload_report = apply_payload(follower, ARGS.w5_payload_g)
            log('W5 payload ' + str(payload_report))
        flight = FlightController(follower)
        if ARGS.com_ff_mode != 'manual':
            from com_ff_controller import ComFfAblationController
            flight = ComFfAblationController(follower, ARGS.com_ff_mode)
        if ARGS.mpc_arm != 'baseline':
            from mpc_graph_1p4 import MpcGraphController
            flight = MpcGraphController(follower, ARGS.mpc_arm)
        # 表 1 三臂前馈（protocol: results/w5_table1_ff/protocol.md）
        # manual=默认（不动）；none=无 CoM 前馈；graph=无手工 CoM + 图耦合 CoM 前馈（附加 wrench，不替换）
        if ARGS.w7_ff_mode == 'none' and ARGS.com_ff_mode == 'manual' and ARGS.mpc_arm == 'baseline':
            from com_ff_controller import ComFfAblationController
            flight = ComFfAblationController(follower, 'none')
            log('表1前馈臂：none（无 CoM 反矩前馈）')
        elif ARGS.w7_ff_mode == 'graph':
            from graph_ff import GraphFfController, audit_apply_verbatim
            from pathlib import Path as _P
            edges = ARGS.w7_ff_edges or os.path.join(
                PROJECT, 'results', 'w5_table1_ff', 'graph_ff_edges.npz')
            assert audit_apply_verbatim(_P(PROJECT) / 'teleop_m1.py',
                                        _P(PROJECT) / 'graph_ff.py'), \
                'graph_ff_controller.apply is not a verbatim copy of FlightController.apply'
            flight = GraphFfController(follower, edges, follower_ids,
                                       gain=float(ARGS.w7_ff_gain))
            log('表1前馈臂：graph（controller 层图耦合 CoM 前馈，edges=%s，AST 审计通过）' % edges)
        log('推力模型=%s；合力/合矩施加base_link质心；A=%s'
            %(flight.thrust_model['name'],flight.allocation.tolist()))
        # 手动输入层（默认关闭）：只写 flight.ref 位置 setpoint，控制器本体不动。
        # 协议 results/manual_flight_v1/protocol.md；偏航被冻结控制器硬锁，见 YAW_LOCKED。
        manual_flight = None
        manual_pad = None
        manual_rows = []
        if ARGS.manual_flight:
            manual_z_min, manual_z_max = [float(v) for v in ARGS.manual_z_range.split(',')]
            manual_flight = ManualFlightInput(
                (0.0, 0.0), HOVER_Z,
                max_speed=ARGS.manual_speed, max_vspeed=ARGS.manual_vspeed,
                xy_limit=ARGS.manual_xy_limit, z_min=manual_z_min, z_max=manual_z_max)
            if ARGS.manual_pad:
                manual_pad = XInputPad()
                log('手动层：XInput 手柄=%s（键盘始终可用）'
                    % ('已连接' if manual_pad.connected else '未连接'))
            else:
                log('手动层：键盘可用（--manual-pad 可加 XInput 手柄）')
            log('手动层安全包络：水平≤%.2fm/s 垂直≤%.2fm/s 水平偏移≤%.2fm 高度∈[%.2f,%.2f]m；'
                '偏航=YAW_LOCKED（冻结控制器）'
                % (ARGS.manual_speed, ARGS.manual_vspeed, ARGS.manual_xy_limit,
                   manual_z_min, manual_z_max))
        # >>> R3-HMI BLOCK-SETUP BEGIN（阶段A v2；默认关闭时本块只把 r3_hmi 置 None）
        r3_hmi = None
        if ARGS.r3_hmi:
            import r3_hmi
            r3_hmi.attach(log_path=ARGS.r3_hmi_log, port=ARGS.r3_hmi_port,
                          host=ARGS.r3_hmi_host, trace_path=ARGS.r3_hmi_trace)
            log('R3-HMI 控制意图通道已开：UDP %s:%d（只写 flight.ref；判据代码路径不动）'
                % (ARGS.r3_hmi_host, ARGS.r3_hmi_port))
            log('R3-HMI 安全包络：水平<=0.5m/s 垂直<=0.3m/s 航向<=30deg/s；'
                'deadman 300ms；急停锁存 1s 后须全松或 arm 才恢复')
        else:
            log('R3-HMI 未开启（默认）：不导入 r3_hmi、不 bind 47801')
        # <<< R3-HMI BLOCK-SETUP END
        # >>> R3-YAW FOLLOW-STEPTEST-SETUP BEGIN（1B 组①：原始数组落盘用）
        yaw_step_t0 = None
        yaw_step_rows = []
        # <<< R3-YAW FOLLOW-STEPTEST-SETUP END

        def manual_stop():
            """手动急停：setpoint 锚定实测位置，并清控制器位置积分（防 windup 漂移）。

            不改 FlightController 代码；手动悬停时清 xi_x/xi_y/zi 三个积分状态，
            否则松键后 KI*xi 仍驱动约 0.18 m/s 的残余漂移（首轮烟测实测 0.191 m/s）。
            """
            position = follower.data.root_pos_w.torch[0].cpu().numpy()
            manual_flight.sync(position)
            flight.ref[:] = manual_flight.setpoint
            for attr in ('xi_x', 'xi_y', 'zi'):
                if hasattr(flight, attr):
                    setattr(flight, attr, 0.0)
            return position

        def save_manual_rows(rows, tag):
            if not rows:
                return None
            if ARGS.manual_trace:
                path = (ARGS.manual_trace if tag == 'demo'
                        else ARGS.manual_trace.replace('.npz', '_%s.npz' % tag))
            else:
                path = os.path.join(PROJECT, 'results', 'manual_flight_v1',
                                    'manual_trace_%s.npz' % tag)
            folder = os.path.dirname(path)
            if folder:
                os.makedirs(folder, exist_ok=True)
            np.savez(path, data=np.asarray(rows, dtype=float), columns=np.asarray(
                ['t','spx','spy','spz','x','y','z','vx','vy','vz','roll','pitch','yaw',
                 'yaw_cmd','held','saturated','scale','leader_q0','follower_q0']))
            log('手动层 trace：%s（%d 帧）' % (path, len(rows)))
            return path
        if not ARGS.headless:
            import omni.timeline
            omni.timeline.get_timeline_interface().set_auto_update(False)
        if not ARGS.headless:
            from isaacsim.core.rendering_manager import ViewportManager

            ViewportManager.set_camera_view(
                "/OmniverseKit_Persp",
                eye=(2.6, -2.8, 1.65),
                target=(0.0, 0.15, 0.72),
            )
            # WM_VIEW=campus (default) opens the viewport facing the campus buildings
            # that live under /World/GLB. WM_VIEW=arm keeps the arm close-up above.
            # Measured building bounds (world): tianshan 天山堂 x[54.5,163.7] y[-592.5,-500.2]
            # z[0,25.6]; helan 贺兰堂 x[-94.5,-0.3] y[-591.9,-498.1] z[0,24.5]. The old
            # target (45.6,-162.9,8) landed on empty ground, which is why the viewport
            # only ever showed the terrain plane.
            _VIEW_PRESETS = {
                # 3/4 aerial, ~250 m out, ~11 deg down: whole teaching-block cluster
                'campus': ((160.0, -760.0, 60.0), (70.0, -520.0, 12.0)),
                # facade elevation for the two main halls
                'facade': ((109.0, -700.0, 18.0), (109.0, -520.0, 13.0)),
                # close drone-height shot in front of 天山堂
                'drone':  ((109.0, -640.0, 14.0), (109.0, -540.0, 12.0)),
                # top-down overview of the whole campus
                'top':    ((60.0, -420.0, 620.0), (60.0, -420.0, 0.0)),
            }
            _view = os.environ.get("WM_VIEW", "campus")
            if _view in _VIEW_PRESETS:
                _eye, _tgt = _VIEW_PRESETS[_view]
                ViewportManager.set_camera_view(
                    "/OmniverseKit_Persp",
                    eye=_eye,
                    target=_tgt,
                )
                log("VIEW preset=%s eye=%s target=%s" % (_view, _eye, _tgt))
                try:
                    import omni.kit.app
                    from omni.kit.viewport.utility import (
                        get_active_viewport, capture_viewport_to_file)
                    for _ in range(24):
                        omni.kit.app.get_app().update()
                    capture_viewport_to_file(
                        get_active_viewport(),
                        os.path.join(BASE, 'results', 'campus_viewcheck', 'campus_open.png'))
                    log('VIEWCHECK 抓帧 results/campus_viewcheck/campus_open.png')
                except Exception as exc:
                    log('VIEWCHECK capture failed: %r' % (exc,))
            # The physics loop owns time; Kit updates are pumped below with
            # playSimulations disabled, including during initial presentation.

        gui_targets = leader_home.copy()
        recorder = EpisodeRecorder(os.path.join(BASE, 'dataset', 'teleop'), log)
        gui_models = []
        window = None
        inspection_window = None
        status_label = None
        manual_label = None
        mode_state = {'mode':'teleop','abort':False}
        def request_patrol():
            mode_state.update(mode='autonomous',abort=False)
        def request_hold():
            if mode_state['mode'] == 'inspection_checkpoint':
                mode_state['checkpoint_takeover'] = True
                return
            if manual_flight is not None and mode_state['mode'] in ('teleop', 'inspection_manual'):
                manual_stop()
                return
            mode_state.update(mode='teleop',abort=True)
        def select_manual_profile(profile):
            if mode_state['mode'] in ('teleop','inspection_manual'):
                position = follower.data.root_pos_w.torch[0].cpu().numpy()
                manual_flight.select_profile(profile,position)
                manual_stop()
                log(f'Manual profile {profile} at {position.tolist()}')
        def request_inspection():
            if mode_state['mode']=='inspection_manual':
                mode_state['resume_inspection'] = True
            elif mode_state['mode'] == 'teleop':
                mode_state.update(mode='inspection',abort=False)
        trigger_model = None
        grip_mode_model = None
        if not ARGS.headless:
            title=('Grasp %s / %.0fg / %.0fmm / mu %.2f'%(ARGS.hover_controller,ARGS.grasp_mass*1000,ARGS.grasp_size*1000,ARGS.grasp_friction)
                   if ARGS.physical_grasp else 'Teleop / Autonomous')
            window = ui.Window('Aerial Manipulator | '+title, width=460, height=780)
            with window.frame:
                with ui.VStack(spacing=6, height=0):
                    ui.Label("Aerial SO-101 Leader -> Follower", height=28)
                    ui.Label("Physics 60 Hz | slew 0.02 rad/frame | timeout 100 ms", height=24)
                    for index, name in enumerate(JOINT_NAMES):
                        with ui.HStack(height=42):
                            ui.Label(name if index < 5 else 'Gripper opening g', width=120)
                            model = ui.SimpleFloatModel(float(gui_targets[index]) if index < 5 else 1.0)
                            gui_models.append(model)
                            ui.FloatSlider(
                                model=model,
                                min=float(leader_limits[index, 0]) if index < 5 else 0.0,
                                max=float(leader_limits[index, 1]) if index < 5 else 1.0,
                                step=0.001,
                            )
                            ui.FloatField(model=model, width=72)
                    ui.Separator(height=8)
                    grip_mode_model = ui.ComboBox(0,'Slider / Keyboard','Trigger angle').model
                    with ui.HStack(height=36):
                        ui.Label('Trigger (deg)',width=120)
                        trigger_model = ui.SimpleFloatModel(25.)
                        ui.FloatSlider(model=trigger_model,min=0.,max=25.,step=.1)
                        ui.FloatField(model=trigger_model,width=72)
                    if manual_flight is not None:
                        ui.Separator(height=8)
                        ui.Label('UAV manual setpoint (keyboard / XInput pad)', height=24)
                        ui.Label('Arrows: move | Ctrl+Up/Down: altitude | F8: take over / hold',
                                 height=40, word_wrap=True)
                        manual_label = ui.Label('MANUAL ready | YAW_LOCKED', word_wrap=True, height=40)
                        with ui.HStack(height=28):
                            ui.Button('Near / manipulation',clicked_fn=lambda: select_manual_profile('near'))
                            ui.Button('Campus / flight',clicked_fn=lambda: select_manual_profile('campus'))
                    status_label = ui.Label("Stabilizing hover...", word_wrap=True, height=72)
                    ui.Label("Use sliders after stabilization/acceptance.", height=28)
                    with ui.HStack(height=32):
                        ui.Button('Autonomous Campus Lap',clicked_fn=request_patrol)
                        ui.Button('Take over / Hold',clicked_fn=request_hold)
                    with ui.HStack(height=32):
                        ui.Button('Start Recording', clicked_fn=recorder.start)
                        ui.Button('Stop / Save', clicked_fn=recorder.stop)
                        ui.Button('Discard', clicked_fn=recorder.discard)

            if ARGS.inspection:
                window.visible = False
                def show_arm_controls():
                    window.visible = True
                    window.focus()
                inspection_window = ui.Window('Campus Flight Controls', width=380, height=280)
                inspection_window.position_x = 70
                inspection_window.position_y = 110
                with inspection_window.frame:
                    with ui.VStack(spacing=5, height=0):
                        ui.Button('Take over / Hold', clicked_fn=request_hold, height=34)
                        ui.Button('Run / Resume RGB-D inspection', clicked_fn=request_inspection, height=34)
                        ui.Label('F8: take over | Enter: resume', height=20)
                        ui.Label('Arrows: move | Ctrl+Up/Down: altitude', height=20)
                        status_label = ui.Label('Stabilizing hover...', word_wrap=True, height=42)
                        if manual_flight is not None:
                            manual_label = ui.Label('MANUAL ready | YAW_LOCKED', word_wrap=True, height=38)
                        ui.Button('Show arm controls', clicked_fn=show_arm_controls, height=24)
                inspection_window.focus()

        sim_source = SimLeaderSource(np.r_[leader_home[:5], gripper_channel.g])
        def source_sample(joint_angles):
            channel = np.asarray(joint_angles, dtype=float).copy()
            channel[5] = gripper_channel.g
            return LeaderSample(channel, time.monotonic(), frame)

        def publish_leader(joint_angles):
            packet = source_sample(joint_angles)
            if grip_mode_model is not None and grip_mode_model.get_item_value_model().as_int==1:
                packet=LeaderSample(np.r_[np.asarray(joint_angles)[:5],
                    np.clip(float(joint_angles[5])/math.radians(25.),0.,1.)],packet.timestamp,frame)
            sim_source.publish(packet.q, packet.timestamp)

        keyboard_subscription = None
        if not ARGS.headless:
            import carb.input
            import omni.appwindow
            input_interface = carb.input.acquire_input_interface()
            keyboard = omni.appwindow.get_default_app_window().get_keyboard()
            def on_keyboard(event, *unused):
                name = str(event.input).split('.')[-1]
                if mode_state['mode'] in ('inspection','inspection_manual','inspection_checkpoint'):
                    if event.type in (carb.input.KeyboardEventType.KEY_PRESS,carb.input.KeyboardEventType.KEY_RELEASE):
                        log(f'Inspection keyboard {name} {event.type} mode={mode_state["mode"]} frame={frame}')
                if (ARGS.inspection and mode_state['mode']=='inspection_manual'
                        and name in ('ENTER','KEY_ENTER') and event.type == carb.input.KeyboardEventType.KEY_PRESS):
                    request_inspection()
                    return True
                if manual_flight is not None:
                    pressed = event.type == carb.input.KeyboardEventType.KEY_PRESS
                    released = event.type == carb.input.KeyboardEventType.KEY_RELEASE
                    if pressed or released:
                        action = manual_flight.on_key(name, pressed)
                        if action == 'stop_pending':
                            if mode_state['mode'] in ('autonomous','inspection','inspection_checkpoint'):
                                request_hold()
                                log('F8 takeover requested')
                            else:
                                manual_stop()
                                log('手动层急停：setpoint 同步到 (%.2f,%.2f,%.2f)m，'
                                    '位置积分清零，原地悬停'
                                    % tuple(manual_flight.setpoint))
                        if action is not None:
                            return True
                key = {'LEFT_BRACKET':'[', 'RIGHT_BRACKET':']'}.get(name)
                if key:
                    if event.type == carb.input.KeyboardEventType.KEY_RELEASE:
                        gripper_channel.held.discard(key)
                    elif event.type == carb.input.KeyboardEventType.KEY_PRESS:
                        gripper_channel.held.add(key)
                return True
            keyboard_subscription = input_interface.subscribe_to_keyboard_events(keyboard, on_keyboard)
        source = sim_source
        if ARGS.source == "serial":
            try:
                source = SerialLeaderSource(ARGS.serial_port)
                log("SerialLeaderSource 已连接")
            except SerialLeaderUnavailable as exc:
                log(f"串口主臂不可用：{exc}")
                source = sim_source
        elif ARGS.source == "replay":
            source = ReplayLeaderSource(lambda t: m1_replay_trajectory(leader_home, t))

        def set_leader_target(target: np.ndarray) -> None:
            full = leader.data.joint_pos.torch.clone()
            full[:, leader_ids] = tensor_row(target)
            full[:, leader_ids[5]] = math.radians(25.) * gripper_channel.g
            leader.actuators.target_command.set_position_index(value=full)

        def set_follower_target(target: np.ndarray) -> None:
            full = follower.data.joint_pos.torch.clone()
            full[:, follower_ids] = tensor_row(target)
            follower.actuators.target_command.set_position_index(value=full)

        def set_follower_velocity(target_velocity: np.ndarray) -> None:
            full = torch.zeros_like(follower.data.joint_vel.torch)
            full[:, follower_ids] = tensor_row(target_velocity)
            if force_guard is not None:
                full[:,follower_ids[5]]=0.
            follower.actuators.target_command.set_velocity_index(value=full)

        sink = SimFollowerSink(
            set_follower_target,
            follower_limits[:, 0],
            follower_limits[:, 1],
            follower_home,
            max_delta_per_frame=0.02,
            timeout_s=0.100,
            velocity_command_fn=set_follower_velocity,
            sample_period_s=DT,
            gripper_channel=gripper_channel,
        )

        udp_state = None
        udp_payload_fn = None
        if ARGS.r3_udp_addr:
            from r3_udp_state import UdpStateBroadcaster, frame_payload
            udp_host, udp_sep, udp_port_s = ARGS.r3_udp_addr.rpartition(':')
            if not udp_sep or not udp_host or not udp_port_s.isdigit():
                raise SystemExit('--r3-udp-addr 需为 host:port，收到 %r' % (ARGS.r3_udp_addr,))
            udp_state = UdpStateBroadcaster(udp_host, int(udp_port_s), float(ARGS.r3_udp_hz)).start()
            udp_payload_fn = frame_payload
            log('阶段3只读 UDP 状态流：%s:%s @ %.0f Hz（只发不收，不写回控制）'
                % (udp_host, udp_port_s, float(ARGS.r3_udp_hz)))

        udp_log_fh = None
        if ARGS.r3_state_log:
            udp_log_fh = open(ARGS.r3_state_log, 'w', encoding='utf-8', buffering=1)
            log('阶段3配对日志：%s（每次发布一条，含独立读的 payload 真值）' % ARGS.r3_state_log)

        frame = 0
        physics_step_times = []
        udp_error_count = [0]
        next_wall_tick = time.perf_counter()
        timeout_logged = False
        clamp_count = 0
        slew_count = 0

        def physics_step(sample: LeaderSample):
            nonlocal frame, next_wall_tick, timeout_logged, clamp_count, slew_count
            now = time.monotonic()
            status = sink.write(sample, now)
            if flight.grip_slip_observer is not None:
                flight.grip_slip_observer(frame)
            if force_guard is not None:
                contact_forces=[float(s.data.normal_force_matrix_w.torch.reshape(-1,3).sum(0).norm())
                                for s in (scene['grasp_fixed'],scene['grasp_moving'])]
                actual=float(follower.data.joint_pos.torch[0,follower_ids[5]])
                guarded=force_guard.update(status.target[5],actual,contact_forces)
                protected=status.target.copy(); protected[5]=guarded
                set_follower_target(protected)
            if status.timed_out and not timeout_logged:
                log(f"主臂数据超时 {status.age_s * 1000.0:.1f}ms：冻结最后目标")
                timeout_logged = True
            if not status.timed_out:
                timeout_logged = False
            clamp_count += int(status.clamped)
            slew_count += int(status.slew_limited)
            # Keep q_target exactly equal to the protected leader command while
            # cancelling the different gravity load caused by the inverted mount.
            gravity_compensation = follower.data.gravity_compensation_forces.torch[
                :, follower.num_base_dofs :
            ].clone()
            if force_guard is not None:
                gravity_compensation[:,follower_ids[5]]=0.
            follower.actuators.target_command.set_effort_index(value=gravity_compensation)
            flight.apply()
            recorder.record(
                follower, follower_ids, sample.q, status.target,
                q2e(follower.data.root_quat_w.torch)[0].cpu().numpy(),
                flight.last_com, flight.last_velocity_command)
            leader.write_data_to_sim()
            follower.write_data_to_sim()
            actuator_write_wall = time.perf_counter()
            simulation.step(render=False)
            if os.environ.get('WM_TIME_INDEX','0') == '1':
                physics_step_times.append(dict(frame=int(frame),
                    actuator_write_wall=actuator_write_wall,
                    simulation_return_wall=time.perf_counter()))
            playback = max(1.,float(ARGS.playback_rate))
            autonomous_motion = mode_state['mode'] in ('autonomous', 'inspection')
            inspection_ui = mode_state['mode'] in ('inspection_checkpoint', 'inspection_manual')
            render_stride = max(1,int(playback)) if autonomous_motion or inspection_ui else 1
            if not ARGS.headless and frame % render_stride == 0:
                simulation.set_setting('/app/player/playSimulations', False)
                try:
                    APP.update()
                    if ARGS.viewport_camera:
                        _lock_viewport_camera(ARGS.viewport_camera)
                finally:
                    simulation.set_setting('/app/player/playSimulations', True)
            scene.update(DT)
            update_trigger(simulation.stage,trigger_path,gripper_channel.g)
            frame += 1
            if udp_state is not None and udp_state.due():
                # 阶段3只读状态流：只读快照 + 只发不收；任何异常都不影响控制。
                try:
                    objects = {}
                    # 只发真刚体位姿：payload 是 RigidObject；post2/push_beam 是静态/kinematic，
                    # grasp_fixed/grasp_moving 是 ContactSensor（没有 root_pos_w，不要往里塞）。
                    for obj_name in ('payload', 'post2', 'push_beam'):
                        try:
                            obj = scene[obj_name]
                        except (KeyError, TypeError):
                            continue
                        obj_data = getattr(obj, 'data', None)
                        pos_attr = getattr(obj_data, 'root_pos_w', None)
                        if pos_attr is None:
                            continue
                        objects[obj_name] = {
                            'pos': pos_attr.torch[0].cpu().numpy().tolist(),
                            'quat_wxyz': obj_data.root_quat_w.torch[0].cpu().numpy().tolist(),
                        }
                    payload = udp_payload_fn(
                        frame=frame,
                        drone={
                            'pos': follower.data.root_pos_w.torch[0].cpu().numpy().tolist(),
                            'quat_wxyz': follower.data.root_quat_w.torch[0].cpu().numpy().tolist(),
                            'euler_deg': q2e(follower.data.root_quat_w.torch)[0].cpu().numpy().tolist(),
                        },
                        arm={
                            'q_rad': follower.data.joint_pos.torch[0, follower_ids].cpu().numpy().tolist(),
                            'qd_rad_s': follower.data.joint_vel.torch[0, follower_ids].cpu().numpy().tolist(),
                        },
                        gripper={'g': float(gripper_channel.g)},
                        objects=objects)
                    if udp_log_fh is not None:
                        # 配对日志：同一帧里**独立**再读一次 payload 真值（不走 payload 字典），
                        # 供事后按 frame 与 UDP 收到的包逐帧比对。
                        try:
                            p_obj = scene['payload']
                            truth = {
                                'pos': p_obj.data.root_pos_w.torch[0].cpu().numpy().tolist(),
                                'quat_wxyz': p_obj.data.root_quat_w.torch[0].cpu().numpy().tolist(),
                            }
                        except (KeyError, TypeError, AttributeError):
                            truth = None
                        rec = dict(payload)
                        rec['payload_truth'] = truth
                        rec['log_t'] = time.perf_counter()
                        udp_log_fh.write(json.dumps(rec, ensure_ascii=False) + '\n')
                    udp_state.publish(payload)
                except Exception as udp_exc:  # noqa: BLE001 - 只读旁路，绝不影响控制
                    udp_state.advance()
                    udp_error_count[0] += 1
                    if udp_error_count[0] == 1:
                        log('UDP 状态流发布失败（已忽略，不影响控制；后续同类错误不再刷屏）：%r' % (udp_exc,))
            if frame % (600 if autonomous_motion else 30) == 0:
                actual_grip = float(follower.data.joint_pos.torch[0, follower_ids[5]])
                log('夹爪 g=%.3f q_grip=%.5frad 估算开口=%.2fmm（非几何实测） 限位=%s 饱和=%s'
                    % (gripper_channel.g, actual_grip, gripper_channel.estimated_mm(actual_grip),
                       np.round(grip_limits,4).tolist(), '是' if status.clamped else '否'))
            if not ARGS.headless:
                # Visible runs are intentionally presented at real-time 60 Hz so
                # Windows input and the Kit UI remain responsive.  Controller
                # integration still uses the fixed physics DT above.
                next_wall_tick += DT / (playback if autonomous_motion else 1.)
                remaining = next_wall_tick - time.perf_counter()
                if remaining > 0.0:
                    time.sleep(remaining)
                elif remaining < -0.25:
                    next_wall_tick = time.perf_counter()
            return status

        # First settle the aircraft.  Acceptance starts only after the height and
        # vertical speed have stayed inside the band for three continuous seconds.
        set_leader_target(leader_home)
        stable_frames = 0
        settle_frames = 0
        for settle_frame in range(round(ARGS.settle / DT)):
            leader_q = leader.data.joint_pos.torch[0, leader_ids].cpu().numpy()
            publish_leader(leader_q)
            physics_step(sim_source.read())
            settle_frames = settle_frame + 1
            current_z_error = abs(float(follower.data.root_pos_w.torch[0, 2]) - HOVER_Z)
            current_vz = abs(float(follower.data.root_lin_vel_w.torch[0, 2]))
            stable_frames = stable_frames + 1 if current_z_error < 0.01 and current_vz < 0.01 else 0
            if stable_frames >= round(3.0 / DT):
                break
        z_error = abs(float(follower.data.root_pos_w.torch[0, 2]) - HOVER_Z)
        settle_euler = q2e(follower.data.root_quat_w.torch)[0].cpu().numpy()
        settle_velocity = follower.data.root_lin_vel_w.torch[0].cpu().numpy()
        log(
            "悬停预稳定实耗 %.2fs（连续稳定窗 %.2fs）：z=%.4fm |z-ref|=%.2fmm vz=%.4fm/s roll/pitch=%.3f/%.3f°，判定=%s"
            % (
                settle_frames * DT,
                stable_frames * DT,
                float(follower.data.root_pos_w.torch[0, 2]),
                z_error * 1000.0,
                float(settle_velocity[2]),
                math.degrees(float(settle_euler[0])),
                math.degrees(float(settle_euler[1])),
                "通过" if stable_frames >= round(3.0 / DT) else "未通过",
            )
        )
        if status_label is not None:
            status_label.text = f"Hover settled: z error {z_error * 1000.0:.2f} mm"

        if ARGS.hover_diagnostic is not None:
            flight.ref[2] = ARGS.hover_diagnostic
            records = []
            for diagnostic_frame in range(1200):
                publish_leader(leader_home)
                physics_step(sim_source.read())
                row = flight.telemetry[-1]
                records.append(np.r_[diagnostic_frame*DT,row[2],flight.ref[2],
                                     float(follower.data.root_lin_vel_w.torch[0,2]),
                                     flight.last_collective,row[15:19],flight.zi,
                                     np.linalg.norm(row[3:5]),
                                     float(np.any((row[15:19]>9.)|(row[15:19]<.15)))])
            a = np.asarray(records)
            prefix = 'hover_v2' if ARGS.hover_controller=='v2' else 'hover'
            path = os.path.join(BASE,prefix+'_diag_%.2f.npz'%flight.ref[2])
            np.savez(path,data=a,columns=np.asarray(['t','z','z_ref','vz','coll','u0','u1','u2','u3','zi','tilt','saturated']))
            e = a[:,1]-a[:,2]
            trend = np.polyval(np.polyfit(a[:,0],a[:,1],1),a[:,0])
            bias = float(e.mean()*1000.)
            drift = float((a[-300:,1].mean()-a[:300,1].mean())*1000.)
            jitter = float(np.std(a[:,1]-trend)*1000.)
            sat = float(a[:,-1].mean()*100.)
            steady = float(e[-300:].mean()*1000.)
            entry = next((i*DT for i in range(len(e)) if np.max(np.abs(e[i:]))<=.003),float('inf'))
            line = '[%s] T3诊断 z_ref=%.2f 常值=%+.4fmm 首末5s差=%+.4fmm 去趋势std=%.4fmm 饱和=%.3f%% 末5s稳态=%+.4fmm 持续进入±3mm=%.3fs 文件=%s' % (time.strftime('%H:%M:%S'),flight.ref[2],bias,drift,jitter,sat,steady,entry,path)
            log(line.split('] ',1)[1])
            with open(os.path.join(BASE,'hover_v2.log' if ARGS.hover_controller=='v2' else 'diag_hover.log'),'a',encoding='utf-8') as f:
                f.write(line+'\n')

        if ARGS.health_corpus:
            from health_fault_collect import run as health_run
            health_run(locals())

        if ARGS.wm_pipeline_view:
            from wm_pipeline_view import show
            show(locals(), ARGS.wm_pipeline_view)

        if ARGS.static_acceptance:
            from flight_static_acceptance import run as static_run
            static_run(locals())

        if ARGS.static_acceptance_multi:
            from flight_static_acceptance_multi import run as static_multi_run
            static_multi_run(locals())

        if ARGS.com_ff_ablation:
            from com_ff_ablation import run as com_ff_run
            com_ff_run(locals())

        if ARGS.w5_domain:
            from w5_domain_collect import run as w5_run
            w5_run(locals())

        if ARGS.w5_wind_calibration:
            from w5_domain_collect import run_wind_calibration as w5_cal
            w5_cal(locals())

        if ARGS.mpc_accept:
            from mpc_accept_1p4 import run as mpc_run
            mpc_run(locals())

        if ARGS.mpc_gui:
            from mpc_gui_1p4 import run as mpc_gui_run
            mpc_gui_run(locals())

        if ARGS.w7_2p2:
            from w7_2p2_runner import run as w7_2p2_run
            w7_2p2_run(locals())

        if ARGS.w7_2p2b_collect:
            from w7_2p2b_collect import run as w7_2p2b_run
            w7_2p2b_run(locals())

        if ARGS.w7_2p2b:
            from w7_2p2b_runner import run as w7_2p2b_eval_run
            w7_2p2b_eval_run(locals())

        if ARGS.w7_2p4_collect:
            from w7_2p4_collect import run as w7_2p4_collect_run
            w7_2p4_collect_run(locals())

        if ARGS.w7_2p4_eval:
            from w7_2p4_eval import run as w7_2p4_eval_run
            w7_2p4_eval_run(locals())

        if ARGS.w7_2p4b_eval:
            from w7_2p4b_eval import run as w7_2p4b_eval_run
            w7_2p4b_eval_run(locals())

        if ARGS.w7_2p4c_place_v2:
            # ④ 放置二版控制律（protocol results/w7_2p4c_0deg_place_v2/protocol.md）
            from w7_2p4c_place_v2 import run as w7_2p4c_place_v2_run
            w7_2p4c_place_v2_run(locals())

        elif ARGS.w7_2p4c_place_v3:
            # ④ 放置三版控制律（protocol results/w7_2p4c_0deg_place_v3/protocol.md）
            from w7_2p4c_place_v3 import run as w7_2p4c_place_v3_run
            w7_2p4c_place_v3_run(locals())

        elif ARGS.w7_2p4c_place_v4:
            # ④ 放置四版控制律（protocol results/w7_2p4c_0deg_place_v4/protocol.md）
            from w7_2p4c_place_v4 import run as w7_2p4c_place_v4_run
            w7_2p4c_place_v4_run(locals())

        elif ARGS.w7_2p4c_task:
            from w7_2p4c_tasks import run as w7_2p4c_run
            w7_2p4c_run(locals())

        if ARGS.t4_ident:
            from t4_ident_task import run as t4_ident_run
            t4_ident_run(locals())

        if ARGS.t5_v2:
            from w7_2p4c_push_v2 import run as t5_v2_run
            t5_v2_run(locals())

        if ARGS.t5_v4:
            # ⑤ 四版：防楔入 + 力闭环 + 俯仰前馈（protocol results/w7_2p4c_0deg/t5_v4/）
            from w7_2p4c_push_v4 import run as t5_v4_run
            t5_v4_run(locals())

        if ARGS.t5_v5:
            # ⑤ 五版：方向分辨 F_x 力环 + 骑顶上限闸（protocol results/w7_2p4c_0deg/t5_v5/）
            from w7_2p4c_push_v5 import run as t5_v5_run
            t5_v5_run(locals())

        if ARGS.t5_v6:
            # ⑤ 六版：关掉俯仰前馈（protocol results/w7_2p4c_0deg/t5_v6/）
            from w7_2p4c_push_v6 import run as t5_v6_run
            t5_v6_run(locals())

        if ARGS.t5_v7:
            # ⑤ 七版：接触点下移 12 mm + 楔入闸下移（protocol results/w7_2p4c_0deg/t5_v7/）
            from w7_2p4c_push_v7 import run as t5_v7_run
            t5_v7_run(locals())

        if ARGS.w7_2p4c_collect_flight:
            from w7_2p4c_collect_flight import run as w7_2p4c_flight_run
            w7_2p4c_flight_run(locals())

        if ARGS.world_model_demo:
            from causal_world_episode import run as world_run
            world_run(locals())

        if ARGS.separated_causal:
            from separated_tracking_collect import run as separated_run
            separated_run(locals())
            if not ARGS.headless:
                from separated_tracking_view import show
                show(locals())

        if ARGS.matched_causal:
            from matched_tracking_collect import run as matched_run
            matched_run(locals())
            if not ARGS.headless:
                from matched_tracking_view import show
                show(locals())

        if ARGS.causal_e1:
            from causal_e1_collect import run
            run(locals())
            if ARGS.causal_e2_view:
                from causal_e2_visual import run as show_e2
                show_e2(locals(),ARGS.causal_e2_view,ARGS.causal_output)

        if ARGS.azimuth_state:
            from probe_azimuth_state import run
            run(locals())

        if ARGS.thrust_audit:
            from probe_thrust_application import run
            run(locals())

        if (ARGS.physical_grasp and not ARGS.causal_calibration_only
                and ARGS.w7_2p4c_task != 'place' and not ARGS.t4_ident
                and not ARGS.t5_v2 and not ARGS.t5_v4 and not ARGS.t5_v5 \
                and not ARGS.t5_v6 and not ARGS.t5_v7):
            # 2.4c place 已在任务内跑完 1.7 抓取相；此处再跑一次 physical_grasp
            # 会在已结束的场景上重做插入对齐，18000 帧后抛 RuntimeError 并污染退出码
            # （summary 已落盘、结果不受影响，但后续跑批被误判为失败）。
            if ARGS.grasp_1p7:
                from grasp_1p7 import run as grasp_1p7_run
                grasp_q = grasp_1p7_run(locals())
            else:
                from physical_grasp import run
                grasp_q = run(locals())
            gui_targets[:] = grasp_q
            for i,model in enumerate(gui_models):
                model.set_value(float(grasp_q[i] if i<5 else gripper_channel.g))

        if ARGS.hover_arm_test:
            records=[]
            for i in range(1200):
                target=leader_home.copy()
                target[1] += .3*math.sin(2*math.pi*.2*i*DT)
                set_leader_target(target)
                physics_step(source_sample(target))
                records.append(np.r_[i*DT,flight.telemetry[-1],
                    follower.data.joint_pos.torch[0,follower_ids].cpu().numpy()])
            a=np.asarray(records)
            np.savez(os.path.join(BASE,'hover_arm_'+ARGS.hover_controller+'.npz'),data=a)
            log('T3动态20s shoulder_lift=±0.3rad@0.2Hz: 高度峰值=%.4fmm 姿态峰值=%.4fdeg 推力阈值饱和=%.4f%% 分配缩放=%.4f%%'
                % (np.max(np.abs(a[:,3]-HOVER_Z))*1000,
                   np.max(np.linalg.norm(a[:,4:6],axis=1))*180/math.pi,
                   np.any((a[:,16:20]>9)|(a[:,16:20]<.15),axis=1).mean()*100,
                   (a[:,20]<.999).mean()*100))

        if ARGS.gripper_calibrate:
            from gripper_metrology import FingerMetrology
            metrology = FingerMetrology(simulation.stage,'/World/envs/env_0/Follower')
            gripper_channel.closed = float(grip_limits[0]+.02)
            calibration=[]
            for angle in (1.4,1.15,.9,.65,.4,.25,.15,.05,-.05,-.1,-.15):
                if not grip_limits[0]+.02 <= angle <= grip_limits[1]-.02:
                    continue
                gripper_channel.g=gripper_channel.normalized(angle)
                for _ in range(150):
                    publish_leader(leader.data.joint_pos.torch[0,leader_ids].cpu().numpy())
                    physics_step(sim_source.read())
                measurement=metrology.measure(follower)
                actual=float(follower.data.joint_pos.torch[0,follower_ids[5]])
                log('夹爪标定 q_cmd=%.5f q_actual=%.5f 开合X方向、固定y=0各深度表面净隙=%s'
                    % (angle,actual,measurement))
                calibration.append([angle,actual,*[measurement.get('y0_depth%d'%d) for d in (30,40,50,60,80)],measurement['patch70_75_min_mm']])
            np.savez(os.path.join(BASE,'gripper_surface_calibration.npz'),data=np.asarray(calibration,dtype=float),
                     columns=np.array(['q_cmd','q_actual','width_depth30','width_depth40','width_depth50','width_depth60','width_depth80','patch70_75_min_mm']))

        if ARGS.gripper_test:
            from gripper_metrology import FingerMetrology
            metrology = FingerMetrology(simulation.stage, '/World/envs/env_0/Follower')
            rows = []
            for test_frame in range(720):
                t = test_frame * DT
                g = 1.0 if t < 2.0 else (1.0-(t-2.0)/2.0 if t < 4.0 else (0.0 if t < 6.0 else 0.5))
                gripper_channel.trigger(g*25.)
                set_leader_target(leader_home)
                measured_trigger=float(leader.data.joint_pos.torch[0,leader_ids[5]])
                actual_g=float(np.clip(measured_trigger/math.radians(25.),0.,1.))
                physics_step(LeaderSample(np.r_[leader_home[:5],actual_g],time.monotonic(),frame))
                q_actual = follower.data.joint_pos.torch[0, follower_ids].cpu().numpy().copy()
                measured=metrology.measure(follower).get('patch70_75_min_mm')
                rows.append(np.r_[t, gripper_channel.g, sink.last_target[5], q_actual,float(measured) if measured is not None else np.nan])
                if test_frame in (119,359,719):
                    log('T1/T2扳机=%.2fdeg g=%.2f 固定指局部y0、z=-深度处净隙(mm)=%s；None=无共同截面'
                        % (g*25.,gripper_channel.g, metrology.measure(follower)))
            test_data = np.asarray(rows)
            out = os.path.join(BASE, 'teleop_gripper_test.npz')
            np.savez(out, data=test_data, columns=np.array(['t','g','q_cmd',*JOINT_NAMES,'actual_width_patch70_75_mm']))
            initial = test_data[119,8]
            onset = np.flatnonzero(np.abs(test_data[120:240,8]-initial) > 0.001)
            lag = float(onset[0]*DT*1000.) if onset.size else float('inf')
            hold = test_data[-300:,8]
            other = test_data[120:360,3:8]
            motion = float(np.ptp(other,axis=0).max())
            log('T1关节响应实测：延迟=%.2fms；闭合段最大回弹=%.6frad；半开保持5s角漂移=%.6frad；相邻5关节最大变化=%.6frad'
                % (lag, np.maximum(np.diff(test_data[120:240,8]),0).max(), np.ptp(hold), motion))
            log('T1逐帧数据：'+out)
            w=test_data[:,9]
            log('T1/T2实际开口：全开=%.3fmm 全闭=%.3fmm 半开=%.3fmm 半开5s漂移=%.6fmm 闭合最大回弹=%.6fmm'
                %(w[119],w[359],w[-300:].mean(),np.ptp(w[-300:]),np.nanmax(np.maximum(np.diff(w[120:240]),0))))
            # Increasing trigger test reads the physical leader sixth joint,
            # rather than passing the slider command directly to the follower.
            gripper_channel.trigger(0.)
            for _ in range(120):
                set_leader_target(leader_home)
                actual=leader.data.joint_pos.torch[0,leader_ids].cpu().numpy().copy()
                actual_g=float(np.clip(actual[5]/math.radians(25.),0.,1.))
                physics_step(LeaderSample(np.r_[actual[:5],actual_g],time.monotonic(),frame))
            log('T2条件化：从理想主臂角切换到实际五关节测量，稳定2s后开始扳机与运动跟随验收')
            trigger_rows=[]
            for i in range(360):
                desired=float(np.clip((i-60)/120.,0.,1.))
                gripper_channel.trigger(desired*25.)
                target=leader_home.copy()
                target[0]+=.15*math.sin(2*math.pi*.2*i*DT)
                set_leader_target(target)
                actual=leader.data.joint_pos.torch[0,leader_ids].cpu().numpy().copy()
                actual_g=float(np.clip(actual[5]/math.radians(25.),0.,1.))
                physics_step(LeaderSample(np.r_[actual[:5],actual_g],time.monotonic(),frame))
                following=follower.data.joint_pos.torch[0,follower_ids].cpu().numpy().copy()
                width=metrology.measure(follower)['patch70_75_min_mm']
                trigger_rows.append(np.r_[i*DT,desired*25.,math.degrees(actual[5]),actual_g,following,width,
                                           np.max(np.abs(actual[:5]-following[:5]))])
            b=np.asarray(trigger_rows,dtype=float)
            np.savez(os.path.join(BASE,'trigger_end_to_end.npz'),data=b,
                     columns=np.array(['t','trigger_cmd_deg','trigger_actual_deg','g_actual',*JOINT_NAMES,'width_mm','arm_error_rad']))
            log('T2实际扳机链路：角度=%.4f→%.4fdeg g=%.5f→%.5f 开口=%.4f→%.4fmm 最大五臂跟随误差=%.6frad'
                %(b[59,2],b[-1,2],b[59,3],b[-1,3],b[59,10],b[-1,10],b[:,11].max()))

        if ARGS.accept:
            # Empirical +0.2 rad direction check.  This is deliberately done in
            # physics instead of inferred from USD joint axes.
            direction_ok = True
            observed_signs = []
            for joint_index, joint_name in enumerate(JOINT_NAMES[:5]):
                before = follower.data.joint_pos.torch[0, follower_ids].cpu().numpy().copy()
                probe = leader_home.copy()
                probe[joint_index] = min(probe[joint_index] + 0.2, follower_limits[joint_index, 1] - 0.02)
                for _ in range(round(0.65 / DT)):
                    set_leader_target(probe)
                    physics_step(source_sample(probe))
                after = follower.data.joint_pos.torch[0, follower_ids].cpu().numpy().copy()
                observed = float(after[joint_index] - before[joint_index])
                expected = float(probe[joint_index] - leader_home[joint_index])
                same_direction = observed * expected > 0.0
                observed_signs.append(1 if same_direction else -1)
                direction_ok = direction_ok and same_direction
                log(
                    f"符号检查 {joint_name}：主臂增量={expected:+.4f}rad，从臂实测增量={observed:+.4f}rad，"
                    f"{'同向' if same_direction else '反向'}"
                )
                for _ in range(round(0.65 / DT)):
                    set_leader_target(leader_home)
                    physics_step(source_sample(leader_home))
            log(f"符号映射实测={observed_signs}，判定={'通过' if direction_ok else '未通过'}")

            # Force one stale packet to verify the >100 ms freeze path and log.
            frozen_before = sink.last_target.copy()
            stale = LeaderSample(np.r_[leader_home[:5]+0.3, 0.0], time.monotonic() - 0.2, frame)
            stale_status = physics_step(stale)
            freeze_delta = float(np.max(np.abs(sink.last_target - frozen_before)))
            log(
                f"超时保护自检：age={stale_status.age_s * 1000.0:.1f}ms，冻结目标变化={freeze_delta:.6f}rad，"
                f"{'通过' if stale_status.timed_out and freeze_delta < 1.0e-9 else '未通过'}"
            )

            # Re-establish a quiet hover after probing before starting metrics.
            for _ in range(round(3.0 / DT)):
                set_leader_target(leader_home)
                leader_measured = leader.data.joint_pos.torch[0, leader_ids].cpu().numpy().copy()
                publish_leader(leader_measured)
                physics_step(sim_source.read())
            log("M1 自动验收开始：连续 60.0s（静态5s + 单关节正弦15s + 多关节40s）")
            metrics = M1Metrics(follower.data.root_pos_w.torch[0].cpu().numpy())
            replay = ReplayLeaderSource(lambda t: m1_replay_trajectory(leader_home, t))
            start_frame = frame
            total_frames = round(60.0 / DT)
            for acceptance_frame in range(total_frames):
                elapsed = acceptance_frame * DT
                replay_sample = replay.read_at(elapsed, time.monotonic())
                set_leader_target(replay_sample.q)
                # S3 supplies the repeatable human-input trajectory to the visible
                # ground leader.  S1 then samples the leader's measured joints; this
                # measured six-vector is the actual teleoperation source.  Comparing
                # against the motor command would incorrectly count leader dynamics
                # as network/follower latency.
                leader_measured = leader.data.joint_pos.torch[0, leader_ids].cpu().numpy().copy()
                publish_leader(leader_measured)
                status = physics_step(sim_source.read())
                leader_actual = leader.data.joint_pos.torch[0, leader_ids].cpu().numpy().copy()
                leader_actual[5] = sink.last_target[5]
                follower_actual = follower.data.joint_pos.torch[0, follower_ids].cpu().numpy().copy()
                position = follower.data.root_pos_w.torch[0].cpu().numpy().copy()
                euler = q2e(follower.data.root_quat_w.torch)[0].cpu().numpy().copy()
                metrics.update(elapsed, position, euler, leader_actual, follower_actual, flight.saturated)
                if acceptance_frame % 30 == 0:
                    max_error = float(np.max(np.abs(follower_actual - leader_actual)))
                    log(
                        "q_leader=%s q_follower=%s |跟踪误差|max=%.4frad |姿态 roll/pitch=%.2f/%.2f° |scale=%.3f |τ=%.3f com_xy=%.3f δpk=%.3f yaw=%.2f° wz=%.3f 推力饱和=%s"
                        % (
                            np.round(leader_actual, 3).tolist(),
                            np.round(follower_actual, 3).tolist(),
                            max_error,
                            math.degrees(float(euler[0])),
                            math.degrees(float(euler[1])),
                            flight.last_scale,
                            flight.last_torque_norm,
                            flight.last_comxy,
                            flight.last_delta_peak,
                            math.degrees(flight.last_yaw),
                            flight.last_wz,
                            "是" if flight.saturated else "否",
                        )
                    )

            phase_ms = metrics.phase_lag_ms()
            raw = np.asarray(flight.telemetry, dtype=np.float64)
            telemetry_path = os.path.join(BASE, 'teleop_rates_' + ARGS.run_tag + '.npz')
            np.savez(telemetry_path, telemetry=raw, dt=DT,
                     columns=np.asarray(['x','y','z','roll','pitch','yaw','wx','wy','wz',
                                         'tx','ty','tz','cx','cy','cz','u0','u1','u2','u3','scale','delta_peak']))
            static = raw[start_frame:start_frame + 300]
            flip = float(np.mean((static[1:,8] * static[:-1,8] < 0.0)
                                 & (np.abs(static[1:,8]) > 1.e-4)))
            hover_quality = bool(static[:,19].min() >= 0.95 and
                                 np.abs(static[:,8]).max() < 0.02 and
                                 static[:,20].max() < 3.0)
            log('逐帧静悬诊断 tag=%s cutoff=%.2fHz scale_min=%.4f |wz|max=%.5f |wz|mean=%.5f wz_mean=%+.5f yaw变化=%+.5fdeg 翻号比例=%.3f delta_peak=%.4fN u范围=[%.4f,%.4f]N'
                % (ARGS.run_tag, ARGS.rate_filter_hz, static[:,19].min(),
                   np.abs(static[:,8]).max(), np.abs(static[:,8]).mean(), static[:,8].mean(),
                   math.degrees(static[-1,5]-static[0,5]), flip, static[:,20].max(),
                   static[:,15:19].min(),static[:,15:19].max()))
            log('逐帧数据已保存：' + telemetry_path)
            static_pass = metrics.static_max_error < 0.02
            phase_pass = np.isfinite(phase_ms) and phase_ms < 100.0
            attitude_pass = metrics.max_roll_deg < 2.0 and metrics.max_pitch_deg < 2.0
            continuity_pass = not metrics.nan_seen and metrics.max_drift_m < 5.0
            log(f"验收-静态保持5s：最大关节误差={metrics.static_max_error:.5f}rad，阈值<0.02000，{'通过' if static_pass else '未通过'}")
            log(f"验收-0.2Hz正弦：相位滞后={phase_ms:.2f}ms，阈值<100.00，{'通过' if phase_pass else '未通过'}")
            log(f"验收-姿态：max|roll|={metrics.max_roll_deg:.3f}°，max|pitch|={metrics.max_pitch_deg:.3f}°，阈值<2.000°，{'通过' if attitude_pass else '未通过'}")
            log(f"验收-连续60s：NaN={'是' if metrics.nan_seen else '否'}，最大位置漂移={metrics.max_drift_m:.4f}m，阈值<5.000m，{'通过' if continuity_pass else '未通过'}")
            log(f"安全器统计：限位夹紧帧={clamp_count}，斜率限幅帧={slew_count}，推力分配饱和帧={metrics.saturation_frames}/{total_frames}")
            all_pass = (
                static_pass
                and phase_pass
                and attitude_pass
                and continuity_pass
                and stable_frames >= round(3.0 / DT)
                and direction_ok
                and hover_quality
            )
            log(f"M1 总判定={'通过' if all_pass else '未通过'}")
            if status_label is not None:
                status_label.text = (
                    f"M1 {'PASS' if all_pass else 'NOT PASSED'} | static {metrics.static_max_error:.4f} rad | "
                    f"lag {phase_ms:.1f} ms | attitude {metrics.max_roll_deg:.2f}/{metrics.max_pitch_deg:.2f} deg"
                )
            # Return ownership to the GUI leader after the repeatable test.
            gui_targets[:] = leader_home
            for model, value in zip(gui_models, gui_targets):
                model.set_value(float(value))
            source = sim_source

        if ARGS.collect_test:
            if stable_frames < round(3.0 / DT):
                raise RuntimeError('悬停预验收未通过：禁止自动采集')
            recorder.start()
            for test_frame in range(600):
                target = m1_replay_trajectory(leader_home, 20.0 + test_frame * DT)
                set_leader_target(target)
                publish_leader(leader.data.joint_pos.torch[0, leader_ids].cpu().numpy())
                physics_step(sim_source.read())
            recorder.stop()

        if ARGS.manual_demo:
            if manual_flight is None:
                raise RuntimeError('--manual-demo 需要 --manual-flight')
            if stable_frames < round(3.0 / DT):
                raise RuntimeError('悬停预验收未通过：禁止手动烟测')
            manual_rows = []
            bounds = {}

            def demo_record():
                position = follower.data.root_pos_w.torch[0].cpu().numpy()
                velocity = follower.data.root_lin_vel_w.torch[0].cpu().numpy()
                euler = q2e(follower.data.root_quat_w.torch)[0].cpu().numpy()
                manual_rows.append(np.r_[
                    frame * DT, manual_flight.setpoint, position, velocity, euler,
                    manual_flight.yaw_cmd, len(manual_flight.held),
                    float(flight.saturated), float(flight.last_scale),
                    float(leader.data.joint_pos.torch[0, leader_ids[0]]),
                    float(follower.data.joint_pos.torch[0, follower_ids[0]])])

            def demo_run(name, press=(), release=(), seconds=1.0, joint=None):
                for key in release:
                    manual_flight.on_key(key, False)
                for key in press:
                    manual_flight.on_key(key, True)
                start = len(manual_rows)
                for index in range(round(seconds / DT)):
                    target = leader_home.copy()
                    if joint is not None:
                        target[joint] = float(np.clip(
                            leader_home[joint]
                            + 0.15 * math.sin(2.0 * math.pi * 0.2 * index * DT),
                            leader_limits[joint, 0], leader_limits[joint, 1]))
                    set_leader_target(target)
                    publish_leader(leader.data.joint_pos.torch[0, leader_ids].cpu().numpy())
                    measured = follower.data.root_pos_w.torch[0].cpu().numpy()
                    flight.ref[:] = manual_flight.update(DT, measured)
                    physics_step(sim_source.read())
                    demo_record()
                bounds[name] = (start, len(manual_rows))

            manual_flight.sync(follower.data.root_pos_w.torch[0].cpu().numpy())
            for _ in range(60):  # 预稳定 1 s，不计入判据
                set_leader_target(leader_home)
                publish_leader(leader.data.joint_pos.torch[0, leader_ids].cpu().numpy())
                measured = follower.data.root_pos_w.torch[0].cpu().numpy()
                flight.ref[:] = manual_flight.update(DT, measured)
                physics_step(sim_source.read())
            manual_rows.clear()
            demo_run('hover', seconds=2.0)                          # 1 悬停
            demo_run('forward', press=('KEY_UP',), seconds=2.0)
            manual_flight.on_key('KEY_UP', False)
            manual_stop()                                           # 3 手动悬停
            demo_run('settle', seconds=2.0)                         #   急停后 2 s 收敛窗
            demo_run('arm', seconds=3.0, joint=0)                   # 4 臂遥操作
            demo_run('descend', press=('LEFT_CONTROL', 'KEY_DOWN'), seconds=1.5)
            demo_run('hold', release=('LEFT_CONTROL', 'KEY_DOWN'), seconds=1.0)
            data = np.asarray(manual_rows, dtype=float)
            hover = data[bounds['hover'][0]:bounds['hover'][1]]
            hover_z_err = float(np.max(np.abs(hover[:, 6] - HOVER_Z)))
            forward = data[bounds['forward'][0]:bounds['forward'][1]]
            forward_dx = float(forward[-1, 4] - forward[0, 4])
            forward_vx_peak = float(np.max(np.abs(forward[:, 7])))
            settle = data[bounds['settle'][0]:bounds['settle'][1]]
            settle_vx = float(np.abs(settle[-1, 7]))
            settle_err = float(np.linalg.norm(settle[-1, 4:7] - settle[-1, 1:4]))
            arm = data[bounds['arm'][0]:bounds['arm'][1]]
            arm_err = float(np.max(np.abs(arm[:, 18] - arm[:, 17])))
            descend = data[bounds['descend'][0]:bounds['descend'][1]]
            descend_dz = float(descend[-1, 6] - descend[0, 6])
            nan_free = bool(np.all(np.isfinite(data[:, :17])))
            saturated_fraction = float(np.mean(data[:, 15] > 0.5))
            checks = [
                ('1 悬停 z 误差≤10mm', hover_z_err * 1000.0 <= 10.0, '%.2f mm' % (hover_z_err * 1000.0)),
                ('2 前移位移≥0.30m 且峰值|vx|≥0.08', forward_dx >= 0.30 and forward_vx_peak >= 0.08,
                 'dx=%.3fm vx_peak=%.3fm/s' % (forward_dx, forward_vx_peak)),
                ('3 急停2s末速≤0.05 且位置误差≤0.05', settle_vx <= 0.05 and settle_err <= 0.05,
                 'vx=%.3fm/s err=%.3fm' % (settle_vx, settle_err)),
                ('4 臂跟踪误差≤0.05rad', arm_err <= 0.05, 'max=%.4f rad' % arm_err),
                ('5 下降 Δz≤-0.15m', descend_dz <= -0.15, 'dz=%.3fm' % descend_dz),
                ('6 无 NaN 且饱和帧<100%', nan_free and saturated_fraction < 1.0,
                 'nan_free=%s sat=%.1f%%' % (nan_free, saturated_fraction * 100.0)),
            ]
            for label, passed, detail in checks:
                log('MANUAL SMOKE %s | %s' % ('PASS' if passed else 'FAIL', label + ' | ' + detail))
            manual_ok = all(item[1] for item in checks)
            log('MANUAL SMOKE RESULT %s（%d/%d）'
                % ('PASSED' if manual_ok else 'FAILED',
                   sum(1 for item in checks if item[1]), len(checks)))
            save_manual_rows(manual_rows, 'demo')
            manual_rows.clear()   # demo 行已落盘；GUI 段单独再记，避免把 demo 当成 gui trace
            manual_flight.sync(follower.data.root_pos_w.torch[0].cpu().numpy())
            flight.ref[:] = manual_flight.setpoint
            set_leader_target(leader_home)

        if not ARGS.headless and ARGS.gripper_test:
            from omni.kit.viewport.utility import get_active_viewport, capture_viewport_to_file
            grip_body = list(leader.body_names).index('gripper_link') if 'gripper_link' in leader.body_names else list(leader.body_names).index('gripper')
            focus = leader.data.body_pos_w.torch[0,grip_body].cpu().numpy()
            ViewportManager.set_camera_view('/OmniverseKit_Persp',
                eye=(focus+np.array([.32,-.32,.18])).tolist(),target=focus.tolist())
            for _ in range(12):
                publish_leader(leader.data.joint_pos.torch[0,leader_ids].cpu().numpy())
                physics_step(sim_source.read())
            capture = capture_viewport_to_file(get_active_viewport(),os.path.join(BASE,'leader_handle.png'))
            for _ in range(30):
                publish_leader(leader.data.joint_pos.torch[0,leader_ids].cpu().numpy())
                physics_step(sim_source.read())
            log('T2把手视图截图请求：leader_handle.png')

        def run_campus_patrol():
            from campus_patrol import plan_perimeter, distance_to_segments
            if not ARGS.campus_usd:
                log('自主巡飞拒绝启动：请先提供--campus-usd')
                return
            plan = plan_perimeter(ARGS.campus_usd)
            route = plan['route']
            mode_state.update(mode='autonomous',abort=False)
            flight.velocity_limit = float(np.clip(ARGS.patrol_speed,.4,8.))
            samples = []
            start_frame_patrol = frame
            lap_start = None
            lap_end = None
            min_clearance = float('inf')
            log('自主模式：建筑=%d 外围闭合航线=%.2fm 巡航高度=%.2fm 速度上限=%.2fm/s 播放=%.1fx 物理dt=1/60'
                % (plan['building_count'],plan['length'],plan['altitude'],flight.velocity_limit,ARGS.playback_rate))
            log('自主模式：航点='+str(route.round(3).tolist()))
            if not ARGS.headless:
                from pxr import UsdGeom,Gf,Vt
                path = UsdGeom.BasisCurves.Define(simulation.stage,'/World/PatrolRoute')
                path.CreateTypeAttr('linear')
                path.CreateCurveVertexCountsAttr([len(route)])
                path.CreatePointsAttr(Vt.Vec3fArray([Gf.Vec3f(*p) for p in route]))
                path.CreateWidthsAttr([1.])
                path.CreateDisplayColorAttr([Gf.Vec3f(.05,.8,1.)])
            # A true controlled climb and transit precede the measured closed lap.
            targets=[np.array([0.,0.,plan['altitude']]),*route]
            reached=0
            for leg,target in enumerate(targets):
                flight.ref[:] = target
                for leg_frame in range(60*1200):
                    if mode_state['abort'] or not APP.is_running():
                        break
                    publish_leader(leader.data.joint_pos.torch[0,leader_ids].cpu().numpy())
                    physics_step(sim_source.read())
                    position=follower.data.root_pos_w.torch[0].cpu().numpy().copy()
                    velocity=follower.data.root_lin_vel_w.torch[0].cpu().numpy().copy()
                    euler=q2e(follower.data.root_quat_w.torch)[0].cpu().numpy()
                    boxes=plan['boxes']
                    offsets=np.maximum(np.maximum(boxes[:,0]-position,position-boxes[:,1]),0.)
                    clearance=float(np.linalg.norm(offsets,axis=1).min())
                    min_clearance=min(min_clearance,clearance)
                    error=float(np.linalg.norm(position-target))
                    cross_track=distance_to_segments(position,route) if lap_start is not None else float('nan')
                    samples.append(np.r_[(frame-start_frame_patrol)*DT,leg,position,velocity,euler,error,cross_track,clearance,flight.last_scale])
                    if not np.isfinite(position).all() or clearance < 1.5:
                        log('自主巡飞中止：非有限状态或建筑碰撞壳净距不足1.5m')
                        mode_state['abort']=True
                        break
                    if not ARGS.headless and leg_frame % max(8,int(ARGS.playback_rate))==0:
                        outward=position[:2]-(plan['lower'][:2]+plan['upper'][:2])/2.
                        outward=outward/max(float(np.linalg.norm(outward)),1.)
                        ViewportManager.set_camera_view('/OmniverseKit_Persp',
                            eye=(position+np.r_[outward*70.,40.]).tolist(),target=position.tolist())
                        status_label.text='AUTONOMOUS | leg %d/6 | error %.2f m | %.1fx playback | elapsed %.1f sim s' % (leg,error,ARGS.playback_rate,(frame-start_frame_patrol)*DT)
                    if leg_frame % 600==0:
                        log('自主巡飞 leg=%d 位置=%s 航点误差=%.3fm 建筑壳净距=%.2fm scale=%.3f'
                            % (leg,np.round(position,2).tolist(),error,clearance,flight.last_scale))
                    if error < .8 and float(np.linalg.norm(velocity)) < .5:
                        reached+=1
                        log('自主巡飞到达 leg=%d t=%.2fs 航点误差=%.4fm' % (leg,(frame-start_frame_patrol)*DT,error))
                        if leg==1:
                            lap_start=position.copy()
                        if leg==len(targets)-1:
                            lap_end=position.copy()
                        if not ARGS.headless:
                            from omni.kit.viewport.utility import get_active_viewport,capture_viewport_to_file
                            capture_viewport_to_file(get_active_viewport(),os.path.join(BASE,'campus_patrol_leg%d.png'%leg))
                        break
                else:
                    mode_state['abort']=True
                    log('自主巡飞中止：单航段超时')
                if mode_state['abort']:
                    break
            trace=np.asarray(samples)
            np.savez(os.path.join(BASE,'campus_patrol_trace.npz'),trace=trace,route=route,
                columns=np.array(['t','leg','x','y','z','vx','vy','vz','roll','pitch','yaw','waypoint_error','cross_track','building_shell_clearance','scale']))
            closure=float(np.linalg.norm(lap_end-lap_start)) if lap_start is not None and lap_end is not None else float('inf')
            ok=reached==len(targets) and not mode_state['abort'] and closure<1.
            lap_rows=trace[trace[:,1]>=2] if len(trace) else trace
            max_cross=float(np.nanmax(lap_rows[:,12])) if len(lap_rows) else float('nan')
            log('自主巡飞验收：%s 到达航点=%d/%d 闭合误差=%.4fm 最大航线偏差=%.4fm 最小建筑壳净距=%.3fm 物理时长=%.2fs'
                % ('通过' if ok else '未通过',reached,len(targets),closure,max_cross,min_clearance,(frame-start_frame_patrol)*DT))
            if not ARGS.headless:
                status_label.text='AUTONOMOUS LAP %s | closure %.3f m | %d/%d waypoints' % ('PASSED' if ok else 'FAILED',closure,reached,len(targets))
            measured = follower.data.root_pos_w.torch[0].cpu().numpy()
            flight.ref[:] = measured
            flight.velocity_limit=VCLAMP
            if manual_flight is not None:
                manual_flight.reanchor(measured)
                manual_stop()
            mode_state.update(mode='teleop',abort=False)

        if ARGS.autopatrol:
            run_campus_patrol()

        def run_inspection():
            from campus_inspection import run as inspect
            from collision_probe import ContactProbe
            contact_probe = ContactProbe(scene, ('body_contact', 'arm_contact'), ARGS.inspection)
            audit_enabled = os.environ.get('WM_STOP_AUDIT', '0') == '1'
            audit_rows = []
            audit_delay_queue = []
            def position():
                return follower.data.root_pos_w.torch[0].cpu().numpy().copy()
            def velocity():
                return follower.data.root_lin_vel_w.torch[0].cpu().numpy().copy()
            def tick():
                if audit_enabled:
                    import sys
                    caller = sys._getframe(1)
                    phase = caller.f_locals.get('phase', 'post_halt_settle' if caller.f_code.co_name == 'run' else caller.f_code.co_name)
                    requested = flight.ref.copy()
                    audit_delay_queue.append(requested.copy())
                    delay_steps = round(float(os.environ.get('WM_COMMAND_DELAY_S', '0')) / DT)
                    flight.ref[:] = audit_delay_queue[max(0, len(audit_delay_queue)-1-delay_steps)]
                publish_leader(leader.data.joint_pos.torch[0,leader_ids].cpu().numpy())
                physics_step(sim_source.read())
                contact_probe.poll(frame=frame, pos=position())
                if audit_enabled:
                    quat = follower.data.root_quat_w.torch[0].cpu().numpy().copy()
                    audit_rows.append(dict(frame=int(frame), time_s=float(frame*DT),
                        phase=phase, guard_wait=int(caller.f_locals.get('guard_wait', 0)),
                        position=position().tolist(), velocity=velocity().tolist(),
                        requested_ref=requested.tolist(), applied_ref=flight.ref.tolist(),
                        ref_velocity=flight.ref_velocity.tolist(),
                        quat_wxyz=[float(x) for x in quat],
                        euler_deg=[float(x) for x in
                                   q2e(follower.data.root_quat_w.torch)[0].cpu().numpy()],
                        contact_frames=contact_probe.contact_frames))
                    flight.ref[:] = requested
                if (ARGS.inspection_handoff_demo and mode_state['mode']=='inspection'
                        and not mode_state.get('demo_handoff') and position()[2]>4.):
                    mode_state['demo_handoff'] = True
                    request_hold()
            def status(message):
                if status_label is not None:
                    status_label.text = message
                if message.startswith(('Inspection takeoff', 'Replanning')):
                    log(message)
            shot_state = {'n': 0, 'k': 0}
            def follow(p):
                # 整机第三人称机位：机位挂在无人机侧后上方，视线钉在机体本身，
                # 这样画面中心是飞机而不是建筑。每 600 步留一张。
                if ARGS.vehicle_shots:
                    ViewportManager.set_camera_view('/OmniverseKit_Persp',
                        eye=(p+np.array([-1.9, 2.4, 1.5])).tolist(),target=p.tolist())
                    shot_state['n'] += 1
                    if shot_state['n'] % 24 == 0 and shot_state['k'] < 12:
                        from omni.kit.viewport.utility import (get_active_viewport,
                                                               capture_viewport_to_file)
                        shot_state['k'] += 1
                        os.makedirs(ARGS.vehicle_shots, exist_ok=True)
                        capture_viewport_to_file(get_active_viewport(), os.path.join(
                            ARGS.vehicle_shots,'vehicle_%02d_f%05d.png'%(shot_state['k'],frame)))
                    return
                # 锁定 USD 相机时不再跟随无人机：视口固定在 CampusView，
                # 才能和 Unity 的 campus 档出同机位对比图。
                if ARGS.viewport_camera:
                    return
                # Sit behind and above the drone, but keep the LOOK-AT point pinned to
                # 天山堂 (measured centre 109,-546,13) instead of the drone itself. Aiming
                # at the drone put the whole viewport on the bare terrain plane.
                ViewportManager.set_camera_view('/OmniverseKit_Persp',
                    eye=(p+[-30.,40.,30.]).tolist(),target=(109.0,-546.0,13.0))
            def resume():
                if manual_flight is None or (ARGS.headless and not ARGS.inspection_handoff_demo):
                    return False
                mode_state.update(mode='inspection_manual',resume_inspection=False,abort=False)
                manual_flight.select_profile('campus',position())
                manual_stop()
                status('MANUAL | Arrows: move | Ctrl+Up/Down: altitude | Enter: resume')
                start_ref = flight.ref.copy()
                log(f'Inspection manual active frame={frame} reference={start_ref.tolist()}')
                maximum = 0.
                measured_start = position()
                horizontal = climb = descent = 0.
                last_height = float(measured_start[2])
                if ARGS.inspection_handoff_demo:
                    manual_flight.on_key('LEFT_CONTROL', True)
                    manual_flight.on_key('UP', True)
                manual_frames = 0
                while APP.is_running() and not mode_state['resume_inspection']:
                    if not ARGS.headless and input_interface.get_keyboard_value(
                            keyboard, carb.input.KeyboardInput.ENTER) > 0:
                        break
                    flight.ref[:] = manual_flight.update(DT,position())
                    maximum = max(maximum, float(np.linalg.norm(flight.ref-start_ref)))
                    tick()
                    measured = position()
                    horizontal = max(horizontal,float(np.linalg.norm(measured[:2]-measured_start[:2])))
                    if manual_flight.last_velocity[2] > 0:
                        climb += max(0.,float(measured[2])-last_height)
                    elif manual_flight.last_velocity[2] < 0:
                        descent += max(0.,last_height-float(measured[2]))
                    last_height = float(measured[2])
                    manual_frames += 1
                    if ARGS.inspection_handoff_demo and manual_frames == 30:
                        manual_flight.on_key('UP', False)
                        manual_flight.on_key('LEFT_CONTROL', False)
                        break
                    if manual_label is not None:
                        if manual_frames % 12 == 0:
                            manual_label.text = manual_flight.label(measured)
                mode_state.update(mode='inspection',abort=False)
                flight.ref[:] = position()
                log(f'Inspection resumed frame={frame} manual reference movement={maximum:.4f} m')
                evidence = dict(profile=manual_flight.profile, horizontal_m=horizontal, climb_m=climb,
                                descent_m=descent, frames=manual_frames,
                                scripted=ARGS.inspection_handoff_demo,
                                resume_position=position().tolist())
                with open(os.path.join(ARGS.inspection,'manual_handoff.json'),'w',encoding='utf-8') as stream:
                    json.dump(evidence,stream,indent=2)
                return APP.is_running()
            def checkpoint():
                mode_state.update(mode='inspection_checkpoint',checkpoint_takeover=False,abort=False)
                flight.ref[:] = position()
                status('CHECKPOINT | Click Take over / Hold or press F8')
                log(f'Inspection physical keyboard checkpoint frame={frame} position={position().tolist()}')
                while APP.is_running() and not mode_state['checkpoint_takeover']:
                    tick()
                mode_state.update(mode='inspection',abort=False)
                return APP.is_running()
            flight.velocity_limit = 2.0
            class TimedInspectionTick:
                def __init__(self):
                    self.last = None
                def __call__(self):
                    before = len(physics_step_times)
                    tick()
                    if len(physics_step_times) > before:
                        self.last = physics_step_times[-1]
            timed_inspection_tick = TimedInspectionTick()
            try:
                result = inspect(ARGS.campus_usd, simulation, scene['inspection_camera'],
                                 position, velocity, flight.ref, timed_inspection_tick, status,
                                 lambda: APP.is_running() and not mode_state['abort'],
                                 ARGS.inspection, None if ARGS.headless else follow, resume,
                                 checkpoint if ARGS.inspection_keyboard_checkpoint else None)
                status(f"Inspection {'PASS' if result['passed'] else 'STOPPED'} | {result.get('result')}")
                log('Inspection result '+str(result))
                probe_out = contact_probe.write()
                if audit_enabled:
                    from pathlib import Path
                    audit_path = Path(ARGS.inspection) / 'global_frames.jsonl'
                    audit_path.write_text(''.join(json.dumps(row)+'\n' for row in audit_rows), encoding='utf-8')
                log('接触探针 sensors=%d/%d 步=%d 接触事件=%d 峰值=%.4fN → %s'
                    % (contact_probe.summary()['sensor_ok'], contact_probe.summary()['sensor_declared'],
                       contact_probe.polled, len(contact_probe.events),
                       contact_probe.max_force, str(probe_out)))
            finally:
                flight.velocity_limit = VCLAMP
                flight.ref[:] = position()
                if manual_flight is not None:
                    manual_flight.reanchor(position())
                    manual_stop()
                mode_state.update(mode='teleop',abort=False)

        if ARGS.inspection:
            request_inspection()
            run_inspection()

        hold_deadline = time.monotonic() + max(0.0, ARGS.hold)
        log("进入可视化人工验收：拖动 M1 Leader Teleoperation 滑条即可控制从臂")
        if manual_flight is not None:
            log("手动层已启用：↑/↓/←/→=前后左右 Ctrl+↑/↓=升降 F8=接管或悬停；"
                "字母键不参与飞控（全部交还 Kit 与输入法，WASD/R/F 均已撤）；"
                "臂滑条照旧可用（YAW_LOCKED）")
        manual_first = True
        while APP.is_running() and (ARGS.headless is False and time.monotonic() < hold_deadline):
            if mode_state['mode']=='autonomous':
                run_campus_patrol()
            elif mode_state['mode']=='inspection':
                run_inspection()
            if gui_models:
                gui_targets[:] = [model.as_float for model in gui_models]
                if gripper_channel.held:
                    gui_targets[5] = gripper_channel.keyboard_step()
                    gui_models[5].set_value(float(gui_targets[5]))
                gripper_channel.g = float(gui_targets[5])
                if grip_mode_model.get_item_value_model().as_int == 1:
                    gripper_channel.trigger(trigger_model.as_float)
                    gui_models[5].set_value(gripper_channel.g)
                gui_targets[5] = gripper_channel.angle(gripper_channel.g)
            if manual_flight is not None and mode_state['mode'] == 'teleop':
                if manual_first:
                    manual_flight.sync(follower.data.root_pos_w.torch[0].cpu().numpy())
                    manual_first = False
                if manual_pad is not None:
                    pad_axes = manual_pad.poll()
                    if pad_axes is not None:
                        manual_flight.on_pad(pad_axes)
                measured = follower.data.root_pos_w.torch[0].cpu().numpy()
                flight.ref[:] = manual_flight.update(DT, measured)
                # >>> R3-YAW FOLLOW-UPSTREAM-MANUAL BEGIN（1B；关闭时 step_yaw 不读它）
                if ARGS.yaw_follow:
                    flight.yaw_rate_cmd = float(manual_flight.yaw_cmd) * YAW_RATE_MAX
                    flight.yaw_inhibit = False
                # <<< R3-YAW FOLLOW-UPSTREAM-MANUAL END
                if manual_label is not None:
                    manual_label.text = manual_flight.label(measured)
                velocity = follower.data.root_lin_vel_w.torch[0].cpu().numpy()
                euler = q2e(follower.data.root_quat_w.torch)[0].cpu().numpy()
                manual_rows.append(np.r_[
                    frame * DT, manual_flight.setpoint, measured, velocity, euler,
                    manual_flight.yaw_cmd, len(manual_flight.held),
                    float(flight.saturated), float(flight.last_scale),
                    float(leader.data.joint_pos.torch[0, leader_ids[0]]),
                    float(follower.data.joint_pos.torch[0, follower_ids[0]])])
            # >>> R3-HMI BLOCK-LOOP BEGIN（阶段A v2；dt 用本循环真实物理步长 DT=1/60，不是 1/30）
            _hmi_out = None
            if r3_hmi is not None and mode_state['mode'] == 'teleop':
                _hmi_out = r3_hmi.apply_to_flight(
                    flight,
                    measured=follower.data.root_pos_w.torch[0].cpu().numpy(),
                    dt=DT)
                if manual_label is not None:
                    manual_label.text = r3_hmi.get().label()
            # <<< R3-HMI BLOCK-LOOP END
            # >>> R3-YAW FOLLOW-UPSTREAM-HMI BEGIN（1B；平级块，HMI 优先于 manual）
            if ARGS.yaw_follow and _hmi_out is not None:
                _sp, _ref, _meta = _hmi_out
                flight.yaw_rate_cmd = float(_sp["yaw_rate"])
                flight.yaw_inhibit = bool(_meta["blocked"] or _meta["latched"])
                flight.yaw_latched = bool(_meta["latched"])
                flight.yaw_blocked = bool(_meta["blocked"])
            # <<< R3-YAW FOLLOW-UPSTREAM-HMI END
            # >>> R3-YAW FOLLOW-STEPTEST-LOOP BEGIN（1B：--yaw-step-trace 决定记录，--yaw-step-test 才驱动命令）
            if ARGS.yaw_step_trace and ARGS.yaw_follow:
                if yaw_step_t0 is None:
                    yaw_step_t0 = frame * DT
                _t = frame * DT - yaw_step_t0
                if ARGS.yaw_step_test:
                    flight.yaw_rate_cmd = 30.0 if 0.5 <= _t < 6.0 else 0.0
                    flight.yaw_inhibit = False
                _q_att = follower.data.root_quat_w.torch
                _e_att = q2e(_q_att)
                yaw_step_rows.append([round(_t, 4), flight.yaw_rate_cmd,
                                      round(math.degrees(flight.last_yaw), 4),
                                      round(flight.last_wz * 57.29577951308232, 4),
                                      round(flight.yaw_rate_des, 4),
                                      round(math.degrees(flight.yaw_des), 4),
                                      round(math.degrees(float(_e_att[0, 0])), 4),
                                      round(math.degrees(float(_e_att[0, 1])), 4),
                                      round(float(flight.last_scale), 5),
                                      1 if flight.saturated else 0,
                                      1 if getattr(flight, 'yaw_latched', False) else 0,
                                      1 if getattr(flight, 'yaw_blocked', False) else 0,
                                      int(time.time() * 1000)])
            # <<< R3-YAW FOLLOW-STEPTEST-LOOP END
            set_leader_target(np.clip(gui_targets, leader_limits[:, 0], leader_limits[:, 1]))
            leader_actual = leader.data.joint_pos.torch[0, leader_ids].cpu().numpy().copy()
            publish_leader(leader_actual)
            status = physics_step(sim_source.read())
            if frame % 30 == 0:
                follower_actual = follower.data.joint_pos.torch[0, follower_ids].cpu().numpy().copy()
                if force_guard is not None and status_label is not None:
                    status_label.text='Compliant grip | %.2f / %.2f N | target %.2f N per jaw | %s'%(
                        force_guard.raw[0],force_guard.raw[1],force_guard.target_force,force_guard.state)
                euler = q2e(follower.data.root_quat_w.torch)[0].cpu().numpy()
                log(
                    "q_leader=%s q_follower=%s |跟踪误差|max=%.4frad |姿态 roll/pitch=%.2f/%.2f° |推力饱和=%s"
                    % (
                        np.round(leader_actual, 3).tolist(),
                        np.round(follower_actual, 3).tolist(),
                        float(np.max(np.abs(follower_actual[:5] - leader_actual[:5]))),
                        math.degrees(float(euler[0])),
                        math.degrees(float(euler[1])),
                        "是" if flight.saturated else "否",
                    )
                )

        if manual_flight is not None:
            save_manual_rows(manual_rows, 'gui')
        # >>> R3-YAW FOLLOW-STEPTEST-DUMP BEGIN（1B 组①：原始逐帧数组，不写 summary）
        if ARGS.yaw_step_trace and yaw_step_rows:
            _dst = ARGS.yaw_step_trace or os.path.join(
                PROJECT, 'results', 'r3_yaw_follow', 'runs', 'yaw_step_trace.jsonl')
            _dir = os.path.dirname(_dst)
            if _dir:
                os.makedirs(_dir, exist_ok=True)
            with open(_dst, 'w', encoding='utf-8', newline='\n') as _f:
                for _row in yaw_step_rows:
                    _f.write(json.dumps({'t': _row[0], 'cmd': _row[1], 'yaw_deg': _row[2],
                                         'yaw_rate_meas': _row[3], 'yaw_rate_des': _row[4],
                                         'yaw_des_deg': _row[5], 'roll_deg': _row[6],
                                         'pitch_deg': _row[7], 'last_scale': _row[8],
                                         'saturated': _row[9], 'latched': _row[10],
                                         'blocked': _row[11], 't_wall': _row[12]}) + '\n')
            log('yaw 阶跃 trace：%s（%d 帧）' % (_dst, len(yaw_step_rows)))
        # <<< R3-YAW FOLLOW-STEPTEST-DUMP END
        if recorder.active:
            recorder.stop()
        source.close()
        log("M1 结束")
    except Exception as exc:
        log(f"M1 异常：{type(exc).__name__}: {exc}")
        log(traceback.format_exc())
        raise
    finally:
        if os.environ.get("WM_FAST_EXIT") == "1":
            sys.stdout.flush(); sys.stderr.flush()
            os._exit(0)
        APP.close()


if __name__ == "__main__":
    main()
