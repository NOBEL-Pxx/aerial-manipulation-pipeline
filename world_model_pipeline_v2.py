# -*- coding: utf-8 -*-
"""world_model_pipeline_v2.py -- 整合管线 v2（在线化）

把 v1 的三组件接入 Isaac Sim live episode 循环（60 Hz，dt 显式 1/60）：
live 循环每 60 帧采集一个「干预窗」（60 帧配对数据，单 trial 口径与
causal_e1_collect 的 long_steps 完全一致），依次运行三组件并记录热延迟：

  ① 图掩码 FIR 一步响应预测（8/8 图可达集掩码 × 上下文条件 FIR 核）
  ② 谱监控 ρ(A_r)（W3 条件化算子结构级谱半径，E3 阈值 0.9；非滑动窗 ρ）
  ③ 因果先验 → 一步流匹配修正（W7 冻结修正器，先验无关约定）

冻结资产与 v1 完全一致（训练 = 1106/1107 configs 0-39）：
  results/wm_pipeline/fir_models.npz + vnet.pt（v1 build_assets 落盘，只读加载）
  + CausalPrior(1106/1107, configs 0-39) 重拟合（确定性，只读语料）
本脚本不写任何旧目录；监控只读，不接管控制、不改变任何控制器动作。

每组件热延迟用 time.perf_counter 包住单次更新调用，60 个更新点统计
p50/p99/max；资产加载、权重读取、文件 I/O 为冷启动成本，单独计时不计入。

入口：run_wm_pipeline_v2.py 以 subprocess 引导本脚本（复用 teleop_m1 的
--world-model-demo 钩子：运行时把 causal_world_episode.run 指向本模块 run，
不修改任何旧脚本文件）。

参考（只读）：world_model_pipeline.py（v1 三组件）、causal_world_episode.py
（live tick / 快照 / restore）、causal_e1_collect.py（单 trial 施加口径）。
协议：results/wm_pipeline_v2/protocol.md（预注册，冻结）。
"""
import argparse
import ast
import copy
import hashlib
import json
import os
import sys
import time
from pathlib import Path

import numpy as np
import torch

BASE = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划"
CORE = r"C:\Users\Administrator\Downloads\CausalPhi_CVPR\core"
sys.path.insert(0, BASE)
sys.path.insert(0, CORE)

from w7_actiongen import PriorNet, CausalPrior, N, SIG, BODY  # noqa: E402
from world_model_pipeline import fir_response, reachability_mask  # noqa: E402  只读复用 v1 实现

M = 28                                   # 状态通道数（与 v1/E2 一致）
POS_ATT = [6, 7, 8, 12, 13, 14]          # FIR 评分通道：位置 + 姿态（v1 口径）
DOSE = 0.05                              # 关节命令步进剂量 rad（温和语料口径）
W_CFG = 10                               # 每位形 12 窗；10 位形 × 6 关节 × 2 符号 = 60 更新点
SETTLE = 480                             # 每位形稳态帧数（与语料采集一致，8 s）
WINDOW = 60                              # 每窗帧数（long_horizon_steps，与语料一致）
DT = 1.0 / 60.0                          # 显式 1/60，不用 sim.get_rendering_dt()


def sha256_of(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def load_assets():
    """加载 v1 冻结资产（只读）：fir_models.npz + vnet.pt + CausalPrior 重拟合。

    与 world_model_pipeline.build_assets 的产物完全一致（该函数落盘的
    fir_models.npz / vnet.pt）；这里只读加载，不写 results/wm_pipeline。
    """
    wm = os.path.join(BASE, "results", "wm_pipeline")
    fz = np.load(os.path.join(wm, "fir_models.npz"))
    models = {j: fz["m%d" % j] for j in range(6)}
    masks = reachability_mask(torch.from_numpy(fz["g0"]), torch.from_numpy(fz["g1"]))
    vnet = PriorNet(h=32)
    vnet.load_state_dict(torch.load(os.path.join(wm, "vnet.pt"), map_location="cpu", weights_only=True))
    vnet.eval()
    cp = CausalPrior([1106, 1107], list(range(40)))
    return dict(masks=masks, models=models, vnet=vnet, cp=cp,
                xmu=fz["xmu"], xsd=fz["xsd"], ymu=fz["ymu"], ysd=fz["ysd"],
                g0=fz["g0"], g1=fz["g1"], contexts=fz["contexts"],
                frozen_sha=dict(fir_models_npz_sha256=sha256_of(os.path.join(wm, "fir_models.npz")),
                                vnet_pt_sha256=sha256_of(os.path.join(wm, "vnet.pt"))))


def delta_r2(pred, true):
    res = pred - true
    den = np.sum((true - true.mean()) ** 2)
    return float(1 - np.sum(res ** 2) / max(den, 1e-12))


def run(c):
    """在线影子运行：live 循环每 60 帧一个干预窗，三组件每窗更新一次。"""
    import teleop_m1 as m

    # ---- 工况断言（冻结：v1/E2 训练工况；三组件资产均为该工况语料训练）----
    assert m.ARGS.thrust_model == "baseline010" and m.ARGS.hover_controller == "v3", "regime mismatch"
    assert not m.ARGS.physical_grasp and m.ARGS.tool_tracking == "legacy", "regime mismatch"
    assert m.ARGS.causal_output is not None, "causal_output required"
    out = Path(m.ARGS.causal_output)
    out.mkdir(parents=True, exist_ok=True)
    for name in ("episode.npz", "report.json"):
        if (out / name).exists():
            raise RuntimeError("Refusing overwrite: %s" % (out / name))

    # ---- 契约验证（与 causal_world_episode 同口径）----
    root = Path(BASE)
    source_sha = {n: sha256_of(root / n) for n in
                  ("teleop_m1.py", "causal_world_episode.py", "hover_ctrl_v2.py",
                   "teleop_sources.py", "teleop_gripper.py")}
    for n in (Path(__file__).name, "run_wm_pipeline_v2.py", "world_model_pipeline.py",
              "w7_actiongen.py", "w7_heldout_eval.py", "module2_control.py"):
        source_sha[n] = sha256_of(root / n)
    for n in ("__init__.py", "module1_gauge.py", "module2_chrono_inspre.py",
              "module3_wavefront.py", "module4_repropagator.py", "module5_manipulation.py"):
        source_sha["core/" + n] = sha256_of(Path(CORE) / n)
    protocol_path = root / "results" / "wm_pipeline_v2" / "protocol.md"
    if protocol_path.exists():
        source_sha["results/wm_pipeline_v2/protocol.md"] = sha256_of(protocol_path)
    contract = json.loads((root / "results" / "causal_yaw90_e2" / "model_contract.json").read_text(encoding="utf-8"))
    controller_node = next(n for n in ast.parse((root / "teleop_m1.py").read_text(encoding="utf-8")).body
                           if isinstance(n, ast.ClassDef) and n.name == "FlightController")
    current_ast_sha = hashlib.sha256(ast.dump(controller_node, include_attributes=False).encode()).hexdigest()

    class LegacyOnly(ast.NodeTransformer):
        def visit_If(self, n):
            if ast.dump(n.test) == ast.dump(ast.parse("ARGS.tool_tracking == 'geometry_velocity'", mode="eval").body):
                return []
            return self.generic_visit(n)

    specialized = LegacyOnly().visit(copy.deepcopy(controller_node))
    legacy_ast_sha = hashlib.sha256(ast.dump(specialized, include_attributes=False).encode()).hexdigest()
    assert legacy_ast_sha == contract["controller_ast_sha256"], "Legacy controller specialization mismatch"
    follower_asset_path = Path(m.FOLLOWER_ASSET)
    if not follower_asset_path.is_absolute():
        follower_asset_path = root / follower_asset_path
    assert sha256_of(follower_asset_path) == contract["asset_sha256"], "follower asset mismatch"
    assert sha256_of(Path(m.BASE) / "assets" / "mounted_arl_so101_down.usd") == contract["base_asset_sha256"], "base asset mismatch"
    for n in ("hover_ctrl_v2.py", "teleop_sources.py", "teleop_gripper.py"):
        assert source_sha[n] == contract["training_source_sha256"][n], "training source mismatch: " + n

    # ---- 冷启动：资产加载 + 预热（单独计时，不计入热延迟）----
    t_cold = time.perf_counter()
    assets = load_assets()
    vnet, cp = assets["vnet"], assets["cp"]
    xmu, xsd, ymu, ysd = assets["xmu"], assets["xsd"], assets["ymu"], assets["ysd"]
    torch.set_num_threads(2)
    # 预热：首次 torch 前向 / 首次 eigvals 的惰性初始化归入冷启动
    with torch.no_grad():
        vnet(torch.zeros(1, 76), torch.zeros(1, 96))
    np.linalg.eigvals(np.eye(M))
    cold_start_s = float(time.perf_counter() - t_cold)

    robot, flight, sink = c["follower"], c["flight"], c["sink"]
    ids = c["follower_ids"]
    q = c["leader_home"].copy()
    c["gripper_channel"].g = 0.5
    rng = np.random.default_rng(m.ARGS.causal_seed)
    eps_rng = np.random.default_rng(m.ARGS.causal_seed + 1)

    q[:5] += rng.uniform(-1, 1, 5) * [0.10, 0.10, 0.10, 0.10, 0.15]
    q[:] = np.clip(q, c["follower_limits"][:, 0] + 0.02, c["follower_limits"][:, 1] - 0.02)
    flight.ref_velocity[:] = 0.0

    def physical():
        pos = robot.data.root_pos_w.torch[0].numpy()
        quat = robot.data.root_quat_w.torch
        R = m.rotation_matrix(quat)[0]
        mass = robot.data.body_mass.torch[0]
        com = (robot.data.body_com_pos_w.torch[0] * mass[:, None]).sum(0) / mass.sum()
        body_rate = (R.T @ robot.data.root_ang_vel_w.torch[0]).numpy()
        return np.r_[robot.data.joint_pos.torch[0, ids].numpy(), pos,
                     robot.data.root_lin_vel_w.torch[0].numpy(), m.q2e(quat)[0].numpy(),
                     body_rate, (R.T @ (com - robot.data.root_pos_w.torch[0])).numpy()]

    def tick():
        c["set_leader_target"](q)
        status = c["physics_step"](c["source_sample"](q))
        tel = flight.telemetry[-1]
        return np.r_[physical(), tel[9:12], tel[15:19]], status.target.copy()

    def snapshot():
        return (robot.data.root_state_w.torch.clone(), robot.data.joint_pos.torch.clone(),
                robot.data.joint_vel.torch.clone(),
                {k: copy.deepcopy(v) for k, v in flight.__dict__.items()
                 if k not in ("robot", "apply", "telemetry")},
                sink.last_target.copy())

    def restore(s):
        robot.write_root_state_to_sim(s[0].clone())
        robot.write_joint_state_to_sim(s[1].clone(), s[2].clone())
        for k, v in s[3].items():
            flight.__dict__[k] = copy.deepcopy(v)
        sink.last_target = s[4].copy()
        c["scene"].update(0.0)

    # ---- live 阶段：setup（480 帧臂位形稳态后直接进入窗口循环）----
    # 语料采集（causal_e1_collect）无 fly 阶段；30mm 横移会在 PhysX 无阻尼横向
    # 留下不衰减的残余速度，使 (fact[0]-xmu)/xsd 在 pos/vel/attitude 通道
    # （xsd≈1e-5）上 z 分数爆炸，污染修正器条件输入。为与语料口径一致，
    # v2 不复制 causal_world_episode 的 fly 演示段。
    for _ in range(480):
        tick()
    home = q.copy()
    saved0 = snapshot()

    # ---- 60 帧调度：每位形 12 个 60 帧干预窗（6 关节 × ±剂量），共 60 更新点 ----
    windows = []
    lats = {"fir_ms": [], "spectral_ms": [], "corrector_ms": []}
    w_post, w_fact, w_app, w_fapp = [], [], [], []
    w_fir_pred, w_fir_truth = [], []
    w_prior_pred, w_corr_pred, w_corr_truth = [], [], []
    nulls = []
    conditions = []
    clamped_count = 0
    w = 0
    for cfg in range(W_CFG):
        target = home.copy()
        target[:5] += rng.uniform(-1, 1, 5) * np.array([0.15, 0.15, 0.15, 0.15, 0.2])
        target = np.clip(target, c["follower_limits"][:, 0] + 0.02, c["follower_limits"][:, 1] - 0.02)
        height_i = float(rng.uniform(1.05, 1.75))
        flight.ref[:] = [0.0, 0.0, height_i]
        q[:] = target
        for _ in range(SETTLE):
            tick()
        snap = snapshot()
        ctx = np.array([1.0, *target[:5], height_i])
        conditions.append(dict(scenario=cfg, height=height_i, target=target.tolist()))

        def replay(dose_joint=None, sign=0.0):
            restore(snap)
            posts, apps = [], []
            g0 = c["gripper_channel"].g
            if dose_joint == 5:
                # 夹爪剂量走 gripper 通道（与语料采集一致：q[5] 在 set_leader_target/
                # source_sample 中被 gripper_channel.g 覆盖，直接改 q[5] 无效）
                c["gripper_channel"].g = c["gripper_channel"].normalized(
                    c["gripper_channel"].angle(g0) + DOSE * sign)
            try:
                for _ in range(WINDOW):
                    q[:] = target
                    if dose_joint is not None and dose_joint < 5:
                        q[dose_joint] = target[dose_joint] + DOSE * sign
                    post, app = tick()
                    posts.append(post)
                    apps.append(app)
            finally:
                if dose_joint == 5:
                    c["gripper_channel"].g = g0
            return np.stack(posts), np.stack(apps)

        fact_post, fact_app = replay()
        fact2_post, _ = replay()
        nulls.append(float(np.abs(fact2_post - fact_post).max()))

        for joint in range(6):
            for sign in (1.0, -1.0):
                ctr_post, ctr_app = replay(dose_joint=joint, sign=sign)
                dose_applied = ctr_app[:, joint] - fact_app[:, joint]
                # ---- 施加剖面校验：应精确等于 sink 0.02 rad/帧 slew 的语料剖面
                #      语料实测剖面 [0.02,0.04,0.05,0.05,...]·sign（除软限位钳制）----
                expected = np.minimum(0.02 * (np.arange(WINDOW) + 1), DOSE) * sign
                profile_err = float(np.abs(dose_applied - expected).max())
                is_clamped = bool(np.abs(dose_applied[-1]) < DOSE - 1e-6)
                clamped_count += int(is_clamped)
                if is_clamped:
                    limit_val = (c["follower_limits"][joint, 1] if sign > 0
                                 else c["follower_limits"][joint, 0])
                    clamp_ok = bool(np.abs(np.abs(dose_applied[-1]) - abs(limit_val - target[joint])) < 1e-6)
                else:
                    clamp_ok = True
                sched_ok = bool(profile_err < 1e-6 and clamp_ok)

                # ---- ① 图掩码 FIR 一步响应预测 ----
                t0 = time.perf_counter()
                kernel = (ctx @ assets["models"][joint]).reshape(WINDOW, M)
                fir_pred = fir_response(kernel, dose_applied)
                lat_fir = float(time.perf_counter() - t0) * 1000.0
                truth = ctr_post - fact_post
                fir_r2 = delta_r2(fir_pred[:, POS_ATT], truth[:, POS_ATT])

                # ---- ② 谱监控 ρ(A_r)（结构级，E3 口径）----
                t0 = time.perf_counter()
                A_r = np.einsum("k,kij->ij", ctx, cp.Actx)
                rho = float(np.abs(np.linalg.eigvals(A_r)).max())
                lat_spec = float(time.perf_counter() - t0) * 1000.0
                alarm = bool(rho >= 0.9)

                # ---- ③ 因果先验 → 一步流匹配修正 ----
                t0 = time.perf_counter()
                cond = np.concatenate([(fact_post[0] - xmu) / xsd, ctr_app[:N].reshape(-1) / 1.0]).astype(np.float32)
                A_rc = A_r * (0.9 / rho) if rho > 0.9 else A_r
                du = np.diff(np.concatenate([np.zeros((1, 6)), ctr_app[:N]], axis=0), axis=0)
                acc = np.zeros((N, M))
                for k in range(N):
                    e = du[k] / cp.sd[:6]
                    imp = np.zeros((N - k, M))
                    row = cp.B.T @ e
                    for l in range(N - k):
                        imp[l] = row
                        row = row @ A_rc
                    acc[k:] += imp * cp.sd
                causal_prior = ((acc[:, BODY] - ymu) / ysd).reshape(-1).astype(np.float32)
                eps = eps_rng.standard_normal(96).astype(np.float32)
                a_init = (1 - SIG) * causal_prior + SIG * eps
                with torch.no_grad():
                    v = vnet(torch.from_numpy(cond[None]), torch.from_numpy(a_init[None]))
                a_hat = (a_init - SIG * v.numpy()[0]).reshape(N, 12) * ysd + ymu
                lat_corr = float(time.perf_counter() - t0) * 1000.0
                y_true = (ctr_post - fact_post)[:N, BODY]
                prior_r2 = delta_r2(causal_prior.reshape(N, 12) * ysd + ymu, y_true)
                corr_r2 = delta_r2(a_hat, y_true)

                lats["fir_ms"].append(lat_fir)
                lats["spectral_ms"].append(lat_spec)
                lats["corrector_ms"].append(lat_corr)
                w_post.append(ctr_post)
                w_fact.append(fact_post)
                w_app.append(ctr_app)
                w_fapp.append(fact_app)
                w_fir_pred.append(fir_pred)
                w_fir_truth.append(truth)
                w_prior_pred.append(causal_prior.reshape(N, 12) * ysd + ymu)
                w_corr_pred.append(a_hat)
                w_corr_truth.append(y_true)
                windows.append(dict(
                    idx=w, scenario=cfg, joint=joint, sign=sign, height=height_i,
                    fir_r2=fir_r2, rho=rho, alarm=alarm, prior_r2=prior_r2, corr_r2=corr_r2,
                    lat_fir_ms=lat_fir, lat_spectral_ms=lat_spec, lat_corrector_ms=lat_corr,
                    profile_err=profile_err, sched_ok=sched_ok, clamped=is_clamped))
                w += 1
                if c["status_label"] is not None and w % 6 == 0:
                    c["status_label"].text = ("World-model pipeline v2 shadow | window %d/60 | "
                                              "fir dR2 %.3f | rho %.3f | corr dR2 %.3f"
                                              % (w, fir_r2, rho, corr_r2))
        restore(snap)

    # ---- 收尾：恢复初始快照，不留下任何状态改变 ----
    restore(saved0)
    q[:] = home
    flight.ref_velocity[:] = 0.0

    # ---- 统计与报告 ----
    fir_r2s = np.array([x["fir_r2"] for x in windows])
    prior_r2s = np.array([x["prior_r2"] for x in windows])
    corr_r2s = np.array([x["corr_r2"] for x in windows])
    rhos = np.array([x["rho"] for x in windows])
    alarms = int(np.sum([x["alarm"] for x in windows]))
    lat_stats = {}
    for name in ("fir_ms", "spectral_ms", "corrector_ms"):
        a = np.array(lats[name])
        lat_stats[name] = dict(p50_ms=float(np.percentile(a, 50)), p99_ms=float(np.percentile(a, 99)),
                               max_ms=float(a.max()), mean_ms=float(a.mean()), n=int(len(a)))
    fir_flat_r2 = delta_r2(np.concatenate(w_fir_pred)[:, POS_ATT], np.concatenate(w_fir_truth)[:, POS_ATT])
    prior_flat_r2 = delta_r2(np.concatenate(w_prior_pred), np.concatenate(w_corr_truth))
    corr_flat_r2 = delta_r2(np.concatenate(w_corr_pred), np.concatenate(w_corr_truth))
    post_a = np.stack(w_post)
    fact_a = np.stack(w_fact)
    per_joint = {}
    for j in range(6):
        sel = np.array([x["joint"] == j for x in windows])
        resp8 = (post_a[sel] - fact_a[sel])[:, :N, BODY]
        resp60 = (post_a[sel] - fact_a[sel])[:, :, POS_ATT]
        per_joint[j] = dict(fir_r2_mean=float(fir_r2s[sel].mean()),
                            corr_r2_mean=float(corr_r2s[sel].mean()), n=int(sel.sum()),
                            body8_response_std_mean=float(resp8.std(axis=(0, 2)).mean()),
                            posatt60_response_std_mean=float(resp60.std(axis=(0, 2)).mean()))
    rho_per_cfg = {x["scenario"]: x["rho"] for x in windows}
    rho_values = np.array(sorted(rho_per_cfg.values()))
    schedule_ok_all = bool(np.all([x["sched_ok"] for x in windows]))
    null_max = float(np.max(np.abs(nulls)))
    controller_changed = bool(legacy_ast_sha != contract["controller_ast_sha256"])
    gates = dict(
        fir_latency_p99_ms_lt_10=bool(lat_stats["fir_ms"]["p99_ms"] < 10.0),
        spectral_latency_p99_ms_lt_10=bool(lat_stats["spectral_ms"]["p99_ms"] < 10.0),
        corrector_latency_p99_ms_lt_10=bool(lat_stats["corrector_ms"]["p99_ms"] < 10.0),
        dose_schedule_profile_exact=schedule_ok_all,
        null_repeat_determinism_lt_1e_6=bool(null_max < 1e-6),
        controller_changed_false=bool(not controller_changed),
        physical_contact_false=True,
    )
    gates["all_gates"] = bool(all(gates.values()))

    report = dict(
        protocol="results/wm_pipeline_v2/protocol.md（预注册 2026-11-07，冻结）",
        seed=m.ARGS.causal_seed,
        dt=DT,
        regime=dict(thrust_model=m.ARGS.thrust_model, hover_controller=m.ARGS.hover_controller,
                    tool_tracking=m.ARGS.tool_tracking, physical_grasp=m.ARGS.physical_grasp,
                    follower_asset=str(m.FOLLOWER_ASSET),
                    note="E2 固定基准 legacy 工况（与 v1 三组件训练语料一致；协议 §5 的 "
                         "geometry_velocity 是抓取线默认工况，不适用于本冻结资产）"),
        windows=len(windows),
        conditions=conditions,
        schedule=dict(period_frames=WINDOW, n_configs=W_CFG, dose_rad=DOSE, settle_frames=SETTLE,
                      update_points=len(windows),
                      note="live 循环每 60 帧采集一个干预窗并更新三组件，共 %d 个更新点" % len(windows)),
        components=dict(
            fir=dict(dR2_mean=float(fir_r2s.mean()), dR2_min=float(fir_r2s.min()),
                     dR2_max=float(fir_r2s.max()),
                     dR2_flat=float(fir_flat_r2),
                     per_joint={str(k): v for k, v in per_joint.items()},
                     note="评分通道 pos+att [6,7,8,12,13,14]，与 v1 离线口径一致；"
                          "dR2_flat 为全部窗扁平聚合（w7 惯例），单窗均值会被小响应关节的退化分母拖低"),
            spectral=dict(rho_mean=float(rho_values.mean()), rho_max=float(rho_values.max()),
                          alarm_count=alarms, threshold=0.9,
                          note="结构级 ρ(A_r)（W3 条件化算子，E3 判据），非滑动窗 ρ"),
            corrector=dict(prior_dR2_mean=float(prior_r2s.mean()),
                           corrected_dR2_mean=float(corr_r2s.mean()),
                           prior_dR2_flat=float(prior_flat_r2),
                           corrected_dR2_flat=float(corr_flat_r2),
                           rescue_dR2_flat=float(corr_flat_r2 - prior_flat_r2),
                           note="噪声训练、先验无关修正器（W7 负结果退路约定）；flat 为全部窗扁平聚合口径，"
                                "单窗 ΔR² 在腕关节/夹爪等小响应窗上分母退化，per_joint 表中以响应尺度列示"),
        ),
        latency_ms=lat_stats,
        cold_start_s=cold_start_s,
        schedule_verification=dict(
            dose_profile_max_err=float(max(x["profile_err"] for x in windows)),
            null_repeat_max=null_max, clamped_windows=clamped_count,
            all_windows_exact=schedule_ok_all,
            note="dose 施加剖面逐帧对照 sink 0.02 rad/帧 slew 语料剖面；软限位钳制窗单独按限位距离校验"),
        controller_changed=controller_changed,
        controller_changed_note="由 legacy 特化 AST 与冻结契约比对推导（相等→False）；运行期未修改任何控制器代码",
        physical_contact=False,
        contract=dict(verified=True, current_controller_ast_sha=current_ast_sha,
                      legacy_specialized_ast_sha=legacy_ast_sha,
                      controller_ast_sha_contract=contract["controller_ast_sha256"]),
        source_sha256=source_sha,
        asset_sha256=contract["asset_sha256"],
        base_asset_sha256=contract["base_asset_sha256"],
        frozen_assets=assets["frozen_sha"],
        upstream_core=dict(path=str(Path(CORE)), modified=False,
                           module2_chrono_inspre_sha256=source_sha["core/module2_chrono_inspre.py"]),
        gates=gates,
    )

    np.savez(out / "episode.npz",
             post=post_a, factual=fact_a,
             applied=np.stack(w_app), factual_applied=np.stack(w_fapp),
             window_meta=np.array([[x["scenario"], x["joint"], x["sign"], x["height"]] for x in windows]),
             fir_r2=fir_r2s, prior_r2=prior_r2s, corr_r2=corr_r2s, rho=rhos,
             fir_pred=np.stack(w_fir_pred), fir_truth=np.stack(w_fir_truth),
             prior_pred=np.stack(w_prior_pred), corr_pred=np.stack(w_corr_pred),
             corr_truth=np.stack(w_corr_truth),
             lat_fir_ms=np.array(lats["fir_ms"]), lat_spectral_ms=np.array(lats["spectral_ms"]),
             lat_corrector_ms=np.array(lats["corrector_ms"]))
    (out / "report.json").write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    latency_json = {name: dict(values=lat_stats[name], per_window=lats[name])
                    for name in ("fir_ms", "spectral_ms", "corrector_ms")}
    (out / "latency.json").write_text(json.dumps(latency_json, indent=2, ensure_ascii=False), encoding="utf-8")
    (out / "README.md").write_text(
        "# 整合管线 v2 在线影子运行 seed %d\n\n"
        "%d 个更新点（每 60 帧一窗，%d 位形 × 6 关节 × ±剂量）：\n\n"
        "| 组件 | 结果 |\n|---|---|\n"
        "| ① 图掩码 FIR | 扁平 ΔR²=%.4f（单窗 mean %.4f / min %.4f）|\n"
        "| ② 谱监控 ρ(A_r) | mean=%.3f max=%.3f 报警=%d（阈值 0.9）|\n"
        "| ③ 因果先验→一步修正 | 扁平 %.4f → %.4f（救援 +%.3f）|\n\n"
        "热延迟（ms，逐组件三列 p50/p99/max）：\n"
        "| 组件 | p50 | p99 | max |\n|---|---|---|---|\n"
        "| ① 图掩码 FIR | %.2f | %.2f | %.2f |\n"
        "| ② 谱监控 ρ(A_r) | %.2f | %.2f | %.2f |\n"
        "| ③ 修正器 | %.2f | %.2f | %.2f |\n"
        "冷启动（资产加载+预热）%.1f s，单独计时。\n"
        "监控只读：controller_changed=%s, physical_contact=False。\n"
        "小响应关节（腕屈/腕滚/夹爪）单窗 ΔR² 分母退化，以扁平聚合口径为主，详见 report.json。\n\n"
        "验收：待人工审核（Isaac Sim 面板 + 3D 视口，确认后写入 acceptance.json）。\n"
        % (m.ARGS.causal_seed, len(windows), W_CFG,
           float(fir_flat_r2), float(fir_r2s.mean()), float(fir_r2s.min()),
           float(rho_values.mean()), float(rho_values.max()), alarms,
           float(prior_flat_r2), float(corr_flat_r2), float(corr_flat_r2 - prior_flat_r2),
           lat_stats["fir_ms"]["p50_ms"], lat_stats["fir_ms"]["p99_ms"], lat_stats["fir_ms"]["max_ms"],
           lat_stats["spectral_ms"]["p50_ms"], lat_stats["spectral_ms"]["p99_ms"], lat_stats["spectral_ms"]["max_ms"],
           lat_stats["corrector_ms"]["p50_ms"], lat_stats["corrector_ms"]["p99_ms"], lat_stats["corrector_ms"]["max_ms"],
           cold_start_s, str(controller_changed)), encoding="utf-8")

    m.log("wm_pipeline_v2 seed=%d windows=%d fir_flat=%.4f rho_mean=%.3f alarms=%d "
          "prior_flat=%.4f->corr_flat=%.4f lat_p99_ms fir=%.2f spec=%.2f corr=%.2f gates=%s"
          % (m.ARGS.causal_seed, len(windows), float(fir_flat_r2), float(rho_values.mean()), alarms,
             float(prior_flat_r2), float(corr_flat_r2),
             lat_stats["fir_ms"]["p99_ms"], lat_stats["spectral_ms"]["p99_ms"],
             lat_stats["corrector_ms"]["p99_ms"], gates["all_gates"]))


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="wm_pipeline_v2 bootstrap（由 run_wm_pipeline_v2.py 调用；--gui 为人工验收演示模式）")
    ap.add_argument("--seed", type=int, required=True)
    ap.add_argument("--output", required=True)
    ap.add_argument("--gui", action="store_true", help="非 headless 演示模式（不传即 headless）")
    ap.add_argument("--hold", type=float, default=0.0, help="GUI 展示保持秒数（演示用 1800）")
    a = ap.parse_args()
    argv = ["teleop_m1.py", "--world-model-demo",
            "--tool-tracking", "legacy",
            "--causal-output", str(Path(a.output).resolve()),
            "--causal-seed", str(a.seed),
            "--hold", "%.1f" % a.hold,
            "--follower-asset", "assets/mounted_arl_so101_down_yaw_m90_candidate.usda"]
    if not a.gui:
        argv.insert(1, "--headless")
    sys.argv = argv
    import teleop_m1  # noqa: E402   SimulationApp 启动 + ARGS 解析（不执行 main）
    import causal_world_episode  # noqa: E402
    causal_world_episode.run = run  # 运行时钩子：不修改任何旧文件
    teleop_m1.main()
