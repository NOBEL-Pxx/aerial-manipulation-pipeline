# -*- coding: utf-8 -*-
"""world_model_rho_0p3.py -- W6 在线 ρ 探测器（0.3）

60 帧滑动窗 VARX 谱半径 ρ 的专门在线探测器：
- 逐帧更新（滑动窗，每帧一个更新点），RollingSpectralMonitor 只读复用（W6 基线）；
- 每满窗更新点记录在线 ρ 与单次更新热延迟（monitor 内部 latency_ms）；
- 收尾时对同一 60 窗用 batch_estimate 批量重算离线 ρ，逐窗比对 |ρ_online−ρ_offline|；
- 监控只读（单原始流，无配对反事实）；诚实口径：ρ<1 不证明稳定、ρ>1 不证明不稳定，
  UNVALIDATED 判别指标（不产生安全结论或控制动作），激励门控统计必须报告。

episode：稳态（setup/settle/static）+ 两段多关节正弦激励（motion_A/B，各 3×60 帧）
+ 尾稳态，共 1920 帧；无 fly 段（0.2 教训：PhysX 无阻尼横向残余速度污染）。

入口：run_wm_rho_0p3.py 以 subprocess 引导本脚本（复用 teleop_m1 的
--world-model-demo 钩子，运行时把 causal_world_episode.run 指向本模块 run，
不修改任何旧脚本文件）。
协议：results/wm_rho_0p3/protocol.md（预注册，冻结）。
参考（只读）：rolling_spectral_monitor.py（W6 基线）、causal_world_episode.py、
results/world_model_w1w6_v1/verified/*（W6 已验证结果）。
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

from rolling_spectral_monitor import RollingSpectralMonitor, batch_estimate  # noqa: E402  只读复用 W6 基线

DT = 1.0 / 60.0


def sha256_of(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def run(c):
    """在线 ρ 探测器：逐帧滑动窗更新 + 离线同窗批量重算比对。"""
    import teleop_m1 as m

    # ---- 工况断言（冻结：与 0.2 同工况，默认 manual 路径，不加任何 com-ff 参数）----
    assert m.ARGS.thrust_model == "baseline010" and m.ARGS.hover_controller == "v3", "regime mismatch"
    assert not m.ARGS.physical_grasp and m.ARGS.tool_tracking == "legacy", "regime mismatch"
    assert m.ARGS.causal_output is not None, "causal_output required"
    out = Path(m.ARGS.causal_output)
    out.mkdir(parents=True, exist_ok=True)
    for name in ("episode.npz", "report.json"):
        if (out / name).exists():
            raise RuntimeError("Refusing overwrite: %s" % (out / name))

    # ---- 契约验证（与 0.2 同口径：legacy 特化 AST == 冻结契约）----
    root = Path(BASE)
    source_sha = {n: sha256_of(root / n) for n in
                  ("teleop_m1.py", "causal_world_episode.py", "rolling_spectral_monitor.py",
                   "hover_ctrl_v2.py", "teleop_sources.py", "teleop_gripper.py")}
    for n in (Path(__file__).name, "run_wm_rho_0p3.py"):
        source_sha[n] = sha256_of(root / n)
    for n in ("__init__.py", "module1_gauge.py", "module2_chrono_inspre.py",
              "module3_wavefront.py", "module4_repropagator.py", "module5_manipulation.py"):
        source_sha["core/" + n] = sha256_of(Path(CORE) / n)
    protocol_path = root / "results" / "wm_rho_0p3" / "protocol.md"
    if protocol_path.exists():
        source_sha["results/wm_rho_0p3/protocol.md"] = sha256_of(protocol_path)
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

    # ---- 冷启动：monitor 构造 + 前 60 帧暖机（含首次 solve/eigvals 惰性初始化）----
    t_cold = time.perf_counter()
    monitor = RollingSpectralMonitor()
    robot, flight, sink = c["follower"], c["flight"], c["sink"]
    ids = c["follower_ids"]
    q = c["leader_home"].copy()
    c["gripper_channel"].g = 0.5
    rng = np.random.default_rng(m.ARGS.causal_seed)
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
        pre = physical()
        u = np.r_[q[:5], c["gripper_channel"].angle(c["gripper_channel"].g),
                  flight.ref, flight.ref_velocity]
        c["set_leader_target"](q)
        c["physics_step"](c["source_sample"](q))
        tel = flight.telemetry[-1]
        state = np.r_[physical(), tel[9:12], tel[15:19]]  # 28 通道（与 0.2/E1 同布局）
        return pre, u, state

    items = []
    stream_pre, stream_u, stream_post, stream_phase = [], [], [], []
    phase = "setup"
    n_cold_frames = 0
    cold_holder = {"s": None}

    def tick_all():
        nonlocal n_cold_frames
        pre, u, state = tick()
        item = monitor.update(pre[6:18], u, state[6:18])
        items.append(item)
        stream_pre.append(pre)
        stream_u.append(u)
        stream_post.append(state)
        stream_phase.append(phase)
        n_cold_frames += 1
        if n_cold_frames == 60:
            cold_holder["s"] = float(time.perf_counter() - t_cold)
        if c["status_label"] is not None and n_cold_frames % 30 == 0:
            n_full_now = sum(1 for it in items if it["rho"] is not None)
            n_unv = sum(1 for it in items if it["status"] == "UNVALIDATED")
            n_cand = sum(1 for it in items if it["consecutive_candidate"])
            rho_now = items[-1]["rho"]
            c["status_label"].text = ("World-model rho probe (0.3) | %s | rho %s | "
                                      "UNVALIDATED %d/%d | candidates %d"
                                      % (phase, ("%.3f" % rho_now) if rho_now is not None else "warmup",
                                         n_unv, n_full_now, n_cand))

    for _ in range(480):
        tick_all()
    phase = "settle"
    for _ in range(480):
        tick_all()
    phase = "static"
    for _ in range(300):
        tick_all()
    home = q.copy()
    times = np.arange(60) / 60
    commands = np.tile(home, (60, 1))
    commands[:, :5] += 0.02 * np.sin(2 * np.pi * times[:, None] * [0.5, 0.7, 0.6, 0.8, 0.4])
    phase = "motion_A"
    for _rep in range(3):
        for command in commands:
            q[:] = command
            tick_all()
    commands_b = np.tile(home, (60, 1))
    commands_b[:, :5] += 0.03 * np.sin(2 * np.pi * times[:, None] * [1.2, 0.9, 1.5, 0.7, 1.1])
    phase = "motion_B"
    for _rep in range(3):
        for command in commands_b:
            q[:] = command
            tick_all()
    phase = "tail"
    q[:] = home
    for _ in range(300):
        tick_all()

    cold_start_s = cold_holder["s"] if cold_holder["s"] is not None else float(time.perf_counter() - t_cold)

    # ---- 在线/离线比对：同一 60 窗批量重算 ----
    pre_a = np.array(stream_pre)
    u_a = np.array(stream_u)
    post_a = np.array(stream_post)
    phases_a = np.array(stream_phase)
    diffs = []
    for j, item in enumerate(items):
        if item["rho"] is not None:
            offline = batch_estimate(pre_a[j - 59:j + 1, 6:18], u_a[j - 59:j + 1], post_a[j - 59:j + 1, 6:18])
            diffs.append(abs(offline - item["rho"]))
    max_diff = float(np.max(diffs)) if diffs else float("nan")

    # ---- 统计 ----
    full = [it for it in items if it["rho"] is not None]
    lats = np.array([it["latency_ms"] for it in full])
    unvalidated = [it for it in full if it["status"] == "UNVALIDATED"]
    insufficient = [it for it in full if it["status"] == "INSUFFICIENT_EXCITATION"]
    n_full = len(full)
    lat_stats = dict(p50_ms=float(np.percentile(lats, 50)), p99_ms=float(np.percentile(lats, 99)),
                     max_ms=float(lats.max()), mean_ms=float(lats.mean()), n=n_full)
    rho_vals = np.array([it["rho"] for it in unvalidated])
    candidates = [it for it in full if it["consecutive_candidate"]]
    static_idx = np.flatnonzero(phases_a == "static")
    static_full = [i for i in static_idx if items[int(i)]["rho"] is not None]
    static_candidates = [i for i in static_full if items[int(i)]["consecutive_candidate"]]
    per_phase = {}
    for ph in ("setup", "settle", "static", "motion_A", "motion_B", "tail"):
        idx = np.flatnonzero(phases_a == ph)
        full_ph = sum(1 for i in idx if items[int(i)]["rho"] is not None)
        unv_ph = sum(1 for i in idx if items[int(i)]["status"] == "UNVALIDATED")
        per_phase[ph] = dict(frames=int(len(idx)), full_windows=int(full_ph), unvalidated=int(unv_ph))

    controller_changed = bool(legacy_ast_sha != contract["controller_ast_sha256"])
    physical_contact = bool(m.ARGS.physical_grasp)
    gates = dict(
        online_offline_rho_max_diff_lt_0p05=bool(max_diff < 0.05),
        update_latency_p99_ms_lt_10=bool(lat_stats["p99_ms"] < 10.0),
        controller_changed_false=bool(not controller_changed),
        physical_contact_false=bool(not physical_contact),
    )
    gates["all_gates"] = bool(all(gates.values()))

    report = dict(
        protocol="results/wm_rho_0p3/protocol.md（预注册 2026-11-07，冻结）",
        seed=m.ARGS.causal_seed,
        dt=DT,
        regime=dict(thrust_model=m.ARGS.thrust_model, hover_controller=m.ARGS.hover_controller,
                    tool_tracking=m.ARGS.tool_tracking, physical_grasp=m.ARGS.physical_grasp,
                    follower_asset=str(m.FOLLOWER_ASSET),
                    note="E2 固定基准 legacy 工况、默认 manual 路径（与 0.2 同工况）"),
        frames=int(len(items)),
        windows_full=n_full,
        windows_unvalidated=int(len(unvalidated)),
        windows_insufficient=int(len(insufficient)),
        schedule=dict(sliding_window=60, threshold=0.9, consecutive=3,
                      phases="setup 480 / settle 480 / static 300 / motion_A 3x60 / motion_B 3x60 / tail 300",
                      note="逐帧滑动窗更新（每帧一个更新点，共 %d 帧）" % len(items)),
        online_offline=dict(max_abs_diff=max_diff, compared=int(len(diffs)),
                            note="离线 = batch_estimate 对同一 60 窗批量重算；判据 < 0.05"),
        rho_discriminator=dict(
            unvalidated_n=int(len(unvalidated)),
            rho_mean=float(rho_vals.mean()) if len(rho_vals) else None,
            rho_median=float(np.median(rho_vals)) if len(rho_vals) else None,
            rho_max=float(rho_vals.max()) if len(rho_vals) else None,
            insufficient_fraction=float(len(insufficient) / max(n_full, 1)),
            candidate_fraction=float(len(candidates) / max(n_full, 1)),
            static_candidate_fraction=float(len(static_candidates) / max(len(static_full), 1)),
            alarm_candidates=int(len(candidates)),
            honest_status="UNVALIDATED raw VARX spectrum discriminator; rho<1 does NOT prove stability; "
                          "rho>1 does NOT prove instability; no safety classification; no control action",
            note="候选 = ρ>0.9 连续 3 窗且激励门控通过，仅为候选不验证故障；"
                 "滑动窗 ρ 在近恒等状态上无信息（激励门控拦截），与 0.2 结构级 ρ(A_r) 是两个口径"),
        per_phase=per_phase,
        latency_ms=lat_stats,
        cold_start_s=cold_start_s,
        controller_changed=controller_changed,
        controller_changed_note="由 legacy 特化 AST 与冻结契约比对推导（相等→False）；运行期未修改任何控制器代码",
        physical_contact=physical_contact,
        physical_contact_note="由 ARGS.physical_grasp 推导（False→场景无接触体/无载荷）",
        contract=dict(verified=True, current_controller_ast_sha=current_ast_sha,
                      legacy_specialized_ast_sha=legacy_ast_sha,
                      controller_ast_sha_contract=contract["controller_ast_sha256"]),
        source_sha256=source_sha,
        asset_sha256=contract["asset_sha256"],
        base_asset_sha256=contract["base_asset_sha256"],
        upstream_core=dict(path=str(Path(CORE)), modified=False),
        gates=gates,
    )

    np.savez(out / "episode.npz",
             pre=pre_a[:, 6:18], inputs=u_a, post=post_a[:, 6:18],
             phases=phases_a,
             online_rho=np.array([it["rho"] if it["rho"] is not None else np.nan for it in items]),
             online_latency_ms=np.array([it["latency_ms"] for it in items]),
             online_status=np.array([it["status"] for it in items]),
             candidate=np.array([int(it["consecutive_candidate"]) for it in items]))
    (out / "monitor.json").write_text(json.dumps(items, indent=2, ensure_ascii=False), encoding="utf-8")
    (out / "report.json").write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    (out / "latency.json").write_text(json.dumps(
        dict(values=lat_stats, per_update_ms=lats.tolist()), indent=2, ensure_ascii=False), encoding="utf-8")
    (out / "README.md").write_text(
        "# W6 在线 ρ 探测器 seed %d（0.3）\n\n"
        "60 帧滑动窗 VARX，%d 帧逐帧更新（%d 满窗更新点）。\n\n"
        "| 指标 | 值 |\n|---|---|\n"
        "| 在线/离线 ρ 最大差 | %.6f（判据 <0.05）|\n"
        "| 更新热延迟 p50/p99/max（ms） | %.2f / %.2f / %.2f（判据 p99<10）|\n"
        "| UNVALIDATED 判别窗 | %d / %d |\n"
        "| 激励不足比例 | %.3f |\n"
        "| 候选报警（连续3窗+激励门控） | %d（候选比例 %.3f，静态段候选比例 %.3f）|\n\n"
        "诚实口径：ρ<1 不证明稳定；ρ>1 不证明不稳定；本探测器为 UNVALIDATED 判别指标，\n"
        "不产生安全结论或控制动作。motion_A 为低幅激励模式（有效判别窗主要来自 motion_B/尾段），\n"
        "门控统计代表性以 per_phase 表为准。\n"
        "监控只读：controller_changed=%s, physical_contact=%s。冷启动 %.1f s 单独计时。\n\n"
        "验收：待人工审核（Isaac Sim 面板 + 3D 视口，确认后写入 acceptance.json）。\n"
        % (m.ARGS.causal_seed, len(items), n_full, max_diff,
           lat_stats["p50_ms"], lat_stats["p99_ms"], lat_stats["max_ms"],
           len(unvalidated), n_full,
           float(len(insufficient) / max(n_full, 1)),
           len(candidates), float(len(candidates) / max(n_full, 1)),
           float(len(static_candidates) / max(len(static_full), 1)),
           str(controller_changed), str(physical_contact), cold_start_s), encoding="utf-8")

    if c["status_label"] is not None:
        c["status_label"].text = ("World-model rho probe (0.3) DONE | max|dRho| %.6f | "
                                  "lat p99 %.2f ms | UNVALIDATED %d/%d | candidates %d | gates %s"
                                  % (max_diff, lat_stats["p99_ms"], len(unvalidated), n_full,
                                     len(candidates), gates["all_gates"]))
    m.log("wm_rho_0p3 seed=%d frames=%d full=%d max_diff=%.6f lat_p99=%.2fms unvalidated=%d "
          "candidates=%d gates=%s"
          % (m.ARGS.causal_seed, len(items), n_full, max_diff, lat_stats["p99_ms"],
             len(unvalidated), len(candidates), gates["all_gates"]))


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="wm_rho_0p3 bootstrap（由 run_wm_rho_0p3.py 调用；--gui 为人工验收演示模式）")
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
