# -*- coding: utf-8 -*-
"""act_task_0p6.py -- 0.6 P1 ACT 任务化（冻结 ACT-8D 闭环，live episode）

把冻结 ACT-8D（lerobot ACTPolicy，ckpt_act_mounted8，4.245M 参数）接入当前
Isaac 栈（90° down+yaw−90 资产 + FlightController v3）的 live 闭环：
- 任务 T0.6 = 定点悬停 + 臂正弦运动（ACT 训练任务族），每 trial 10 s（600 帧）；
- 10 Hz 重规划：每次观测 31D → 预测 50 块，执行前 6 个 60 Hz 步；
- 接口适配（预注册）：z_dot→ref_velocity[2]（v3 速度前馈）；yaw_rate 无接口不执行
  （v3 恒锁 yaw=0，记录幅值作诊断）；臂 6 维绝对位置→leader/sink；gripper→channel。
- 成功率判据见 results/act_task_0p6/protocol.md（≥8/10 为门槛）。

已知域差（预注册）：ACT 训练于旧 flat 挂载 + 旧自定义控制器；本栈为 down+yaw−90
+ v3。臂运动学同源，机体动力学映射不同；悬停指标失败按负结果 + 域差假设记录。

入口：run_act_task_0p6.py subprocess 引导（复用 --world-model-demo 钩子）。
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
CKPT = Path(r"C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat\ckpt_act_mounted8")
sys.path.insert(0, BASE)
sys.path.insert(0, CORE)

DT = 1.0 / 60.0
N_TRIALS = 10
TRIAL_FRAMES = 600          # 10 s
CHUNK_EXEC = 6              # 每块执行前 6 步（10 Hz 重规划）
Q_MID = np.array([0.0, 0.2, -0.6, 0.5, 0.0, 0.3])
BASE_SLOT = 1
Z_OK = 0.05                 # |z - z_ref| 判据（m）
TILT_OK_DEG = 3.0
SAT_OK = 0.01               # 推力分配饱和帧占比 < 1%
CLAMP_OK = 0.02             # 软限位钳制帧 < 2%
SLEW_OK = 0.05              # sink 摆动削波帧 < 5%


def sha256_of(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def run(c):
    """ACT 闭环任务：N_TRIALS 个 10 s trial，成功率 + 真实物理指标。"""
    import teleop_m1 as m

    assert m.ARGS.thrust_model == "baseline010" and m.ARGS.hover_controller == "v3", "regime mismatch"
    assert not m.ARGS.physical_grasp and m.ARGS.tool_tracking == "legacy", "regime mismatch"
    assert m.ARGS.causal_output is not None, "causal_output required"
    out = Path(m.ARGS.causal_output)
    out.mkdir(parents=True, exist_ok=True)
    for name in ("episode.npz", "report.json"):
        if (out / name).exists():
            raise RuntimeError("Refusing overwrite: %s" % (out / name))

    # ---- 契约验证（与 0.2/0.3 同口径）----
    root = Path(BASE)
    source_sha = {n: sha256_of(root / n) for n in
                  ("teleop_m1.py", "causal_world_episode.py", "hover_ctrl_v2.py",
                   "teleop_sources.py", "teleop_gripper.py")}
    for n in (Path(__file__).name, "run_act_task_0p6.py"):
        source_sha[n] = sha256_of(root / n)
    for n in ("__init__.py", "module1_gauge.py", "module2_chrono_inspre.py",
              "module3_wavefront.py", "module4_repropagator.py", "module5_manipulation.py"):
        source_sha["core/" + n] = sha256_of(Path(CORE) / n)
    protocol_path = root / "results" / "act_task_0p6" / "protocol.md"
    if protocol_path.exists():
        source_sha["results/act_task_0p6/protocol.md"] = sha256_of(protocol_path)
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

    # ---- 冷启动：ACT 冻结权重加载（GPU，单独计时）----
    t_cold = time.perf_counter()
    assert torch.cuda.is_available(), "0.6 需要 CUDA（ACT 推理）"
    from safetensors.torch import load_file  # noqa: E402
    from lerobot.policies.act.configuration_act import ACTConfig  # noqa: E402
    from lerobot.policies.act.modeling_act import ACTPolicy  # noqa: E402
    cfg = ACTConfig.from_pretrained(str(CKPT))
    cfg.device = "cuda"
    policy = ACTPolicy(cfg)
    policy.load_state_dict(load_file(str(CKPT / "model.safetensors")), strict=True)
    policy = policy.cuda().eval()
    n_policy_params = sum(p.numel() for p in policy.parameters())
    cold_start_s = float(time.perf_counter() - t_cold)
    source_sha["ckpt_act_mounted8/model.safetensors"] = sha256_of(CKPT / "model.safetensors")
    source_sha["ckpt_act_mounted8/config.json"] = sha256_of(CKPT / "config.json")

    robot, flight = c["follower"], c["flight"]
    ids = c["follower_ids"]
    rng = np.random.default_rng(m.ARGS.causal_seed)
    q = c["leader_home"].copy()
    c["gripper_channel"].g = c["gripper_channel"].normalized(Q_MID[5])

    def obs_vector():
        pos = robot.data.root_pos_w.torch[0].cpu().numpy()
        quat = robot.data.root_quat_w.torch[0].cpu().numpy()
        linvel = robot.data.root_lin_vel_w.torch[0].cpu().numpy()
        angvel = robot.data.root_ang_vel_w.torch[0].cpu().numpy()
        armq = robot.data.joint_pos.torch[0, ids].cpu().numpy()
        armdq = robot.data.joint_vel.torch[0, ids].cpu().numpy()
        R = m.rotation_matrix(robot.data.root_quat_w.torch)[0].cpu().numpy()
        mass = robot.data.body_mass.torch[0].cpu().numpy()
        com = (robot.data.body_com_pos_w.torch[0].cpu().numpy() * mass[:, None]).sum(0) / mass.sum()
        com_body = R.T @ (com - pos)
        oh = np.zeros(3, dtype=np.float32)
        oh[BASE_SLOT] = 1.0
        return np.concatenate([oh, np.r_[pos, quat, linvel, angvel, armq, armdq, com_body]]).astype(np.float32)

    def tick(q_cmd):
        c["set_leader_target"](q_cmd)
        status = c["physics_step"](c["source_sample"](q_cmd))
        z = float(robot.data.root_pos_w.torch[0, 2])
        euler = m.q2e(robot.data.root_quat_w.torch)[0].cpu().numpy()
        armq = robot.data.joint_pos.torch[0, ids].cpu().numpy()
        return status, z, euler, armq

    trials = []
    all_states = []
    lats = []
    q[:5] = Q_MID[:5]
    flight.ref[:] = [0.0, 0.0, 1.5]
    flight.ref_velocity[:] = 0.0
    for _ in range(480):
        tick(q)

    for trial in range(N_TRIALS):
        z0 = float(rng.uniform(1.40, 1.60))
        q0 = Q_MID + np.array([*rng.uniform(-0.02, 0.02, 5), 0.0])
        q[:5] = q0[:5]
        c["gripper_channel"].g = c["gripper_channel"].normalized(q0[5])
        flight.ref[:] = [0.0, 0.0, z0]
        flight.ref_velocity[:] = 0.0
        for _ in range(300):
            tick(q)

        z_ref = z0
        z_hist, tilt_hist, sat_hist = [], [], []
        clamped_frames, slew_frames = 0, 0
        finite = True
        prev_applied = None
        chunk = None
        states = []
        for k in range(TRIAL_FRAMES):
            if k % CHUNK_EXEC == 0:
                obs31 = obs_vector()
                obs_t = torch.from_numpy(obs31[None]).cuda()
                with torch.inference_mode():
                    t0 = time.perf_counter()
                    chunk = policy.predict_action_chunk(
                        {"observation.environment_state": obs_t,
                         "observation.state": obs_t[:, 3:]})
                    torch.cuda.synchronize()
                    lats.append((time.perf_counter() - t0) * 1000.0)
            act = chunk[0, k % CHUNK_EXEC].cpu().numpy()
            z_dot = float(act[0])
            yaw_cmd = float(act[1])
            z_ref += z_dot * DT
            flight.ref[2] = z_ref
            flight.ref_velocity[2] = z_dot
            q[:5] = act[2:7]
            c["gripper_channel"].g = c["gripper_channel"].normalized(float(act[7]))
            status, z, euler, armq = tick(q)
            states.append(np.r_[z, euler, armq])
            z_hist.append(abs(z - z_ref))
            tilt_hist.append(np.linalg.norm(euler[:2]) * 180.0 / np.pi)
            sat_hist.append(1.0 if flight.last_scale < 0.999 else 0.0)
            clamped_frames += int(status.clamped)
            if prev_applied is not None and np.max(np.abs(q[:5] - prev_applied[:5])) > 0.02 + 1e-6:
                slew_frames += 1
            prev_applied = status.target.copy()
            if not np.isfinite(states[-1]).all():
                finite = False
        states = np.array(states)
        z_ok_frac = float(np.mean(np.array(z_hist) <= Z_OK))
        tilt_ok = bool(np.max(np.array(tilt_hist)) <= TILT_OK_DEG)
        sat_frac = float(np.mean(np.array(sat_hist)))
        clamp_frac = clamped_frames / TRIAL_FRAMES
        slew_frac = slew_frames / TRIAL_FRAMES
        success = bool(finite and clamp_frac < CLAMP_OK and slew_frac < SLEW_OK
                       and z_ok_frac >= 0.90 and tilt_ok and sat_frac < SAT_OK)
        trials.append(dict(
            trial=trial, success=success, z0=z0, finite=finite,
            z_ok_frac=z_ok_frac, z_err_max_m=float(np.max(np.array(z_hist))),
            tilt_max_deg=float(np.max(np.array(tilt_hist))), sat_frac=sat_frac,
            clamp_frac=clamp_frac, slew_frac=slew_frac,
            arm_end=np.round(robot.data.joint_pos.torch[0, ids].cpu().numpy(), 4).tolist()))
        all_states.append(states)
        if c["status_label"] is not None:
            c["status_label"].text = ("ACT task 0.6 | trial %d/10 %s | z_ok %.0f%% | tilt %.1f deg"
                                      % (trial + 1, "PASS" if success else "FAIL", z_ok_frac * 100,
                                         float(np.max(np.array(tilt_hist)))))

    success_rate = float(np.mean([t["success"] for t in trials]))
    lat_a = np.array(lats)
    yaw_stats = None  # 保留占位：yaw_cmd 未执行，诊断记录在下方
    controller_changed = bool(legacy_ast_sha != contract["controller_ast_sha256"])
    physical_contact = bool(m.ARGS.physical_grasp)
    gates = dict(
        task_success_rate_ge_0p8=bool(success_rate >= 0.8),
        controller_changed_false=bool(not controller_changed),
        physical_contact_false=bool(not physical_contact),
    )
    gates["all_gates"] = bool(all(gates.values()))

    report = dict(
        protocol="results/act_task_0p6/protocol.md（预注册 2026-11-07，冻结）",
        seed=m.ARGS.causal_seed,
        dt=DT,
        regime=dict(thrust_model=m.ARGS.thrust_model, hover_controller=m.ARGS.hover_controller,
                    tool_tracking=m.ARGS.tool_tracking, physical_grasp=m.ARGS.physical_grasp,
                    follower_asset=str(m.FOLLOWER_ASSET),
                    note="E2 固定基准 legacy 工况；无接触体（本任务无抓取）"),
        task=dict(name="T0.6 定点悬停 + ACT 闭环臂正弦运动", trials=N_TRIALS, frames_per_trial=TRIAL_FRAMES,
                  replan_hz=10.0, chunk_executed_steps=CHUNK_EXEC,
                  q_mid=Q_MID.tolist(), z0_range=[1.40, 1.60]),
        act=dict(checkpoint=str(CKPT), parameters=n_policy_params, device="cuda",
                 obs="onehot(3)+pos3+quat4+linvel3+angvel3+armq6+armdq6+com3(body)",
                 action="[z_dot, yaw_rate, pan, lift, elbow, wrist_flex, wrist_roll, gripper]",
                 interface=dict(z_dot="flight.ref_velocity[2]（v3 速度前馈）",
                                yaw_rate="不执行（v3 无偏航角速度接口，恒锁 yaw=0），仅诊断",
                                arm="绝对关节位置 → leader/sink（0.02 rad/帧摆动）",
                                gripper="channel.normalized(角)"),
                 inference_latency_ms=dict(p50=float(np.percentile(lat_a, 50)),
                                           p95=float(np.percentile(lat_a, 95)),
                                           max=float(lat_a.max()), n=int(len(lat_a)))),
        result=dict(success_rate=success_rate, n_success=int(sum(t["success"] for t in trials)),
                    per_trial=trials),
        criteria=dict(z_ok_m=Z_OK, z_ok_frac_min=0.90, tilt_deg_max=TILT_OK_DEG, sat_frac_max=SAT_OK,
                      clamp_frac_max=CLAMP_OK, slew_frac_max=SLEW_OK),
        honest=dict(
            domain_gap="ACT 训练于旧 flat 挂载 + 旧自定义控制器；本栈 down+yaw−90 + v3。"
                       "臂运动学同源，机体动力学映射不同；悬停失败按负结果+域差假设记录，"
                       "不归因为 ACT 本身差，不调增益刷指标",
            contact_metrics="本任务无接触体：真实接触/抬升/保持与力/滑移指标不适用"
                            "（属抓取线 P2/yaw90_grasp_v1）；0.6 只测悬停+臂闭环成功率",
            yaw_note="yaw_rate 命令未执行（接口不存在），其分布未统计；如需执行需预注册新接口",
            frozen="ACT 冻结推理，绝不微调；不与其他策略对比"),
        cold_start_s=cold_start_s,
        controller_changed=controller_changed,
        controller_changed_note="由 legacy 特化 AST 与冻结契约比对推导（相等→False）",
        physical_contact=physical_contact,
        physical_contact_note="由 ARGS.physical_grasp 推导（False→场景无接触体）",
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
             states=np.stack(all_states),
             trial_success=np.array([t["success"] for t in trials]),
             inference_latency_ms=lat_a)
    (out / "report.json").write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    (out / "latency.json").write_text(json.dumps(dict(
        inference_ms=dict(p50=float(np.percentile(lat_a, 50)), p95=float(np.percentile(lat_a, 95)),
                          max=float(lat_a.max())), per_plan=lat_a.tolist()),
        indent=2, ensure_ascii=False), encoding="utf-8")
    (out / "README.md").write_text(
        "# 0.6 ACT 任务化 seed %d\n\n"
        "任务 T0.6：定点悬停 + 冻结 ACT-8D 闭环臂正弦运动，%d trials × 10 s。\n\n"
        "| 指标 | 值 |\n|---|---|\n"
        "| 任务成功率 | %.1f%%（%d/%d，门槛 ≥80%%）|\n"
        "| ACT 推理延迟 p50/p95/max（ms） | %.2f / %.2f / %.2f |\n"
        "| 冷启动（权重加载） | %.1f s |\n\n"
        "诚实口径：ACT 训练于旧 flat 挂载+旧控制器，本栈为 down+yaw−90+v3（域差已预注册）；\n"
        "yaw_rate 无接口未执行；本任务无接触体，接触/力/滑移指标不适用。逐 trial 明细见 report.json。\n"
        "监控/策略只读：controller_changed=%s, physical_contact=%s。\n\n"
        "验收：待人工审核（Isaac Sim 面板 + 3D 视口，确认后写入 acceptance.json）。\n"
        % (m.ARGS.causal_seed, N_TRIALS, success_rate * 100, int(sum(t["success"] for t in trials)),
           N_TRIALS, float(np.percentile(lat_a, 50)), float(np.percentile(lat_a, 95)),
           float(lat_a.max()), cold_start_s, str(controller_changed), str(physical_contact)),
        encoding="utf-8")

    m.log("act_task_0p6 seed=%d success=%d/%d (%.1f%%) lat p50=%.2fms p95=%.2fms gates=%s"
          % (m.ARGS.causal_seed, int(sum(t["success"] for t in trials)), N_TRIALS,
             success_rate * 100, float(np.percentile(lat_a, 50)), float(np.percentile(lat_a, 95)),
             gates["all_gates"]))


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="act_task_0p6 bootstrap（由 run_act_task_0p6.py 调用）")
    ap.add_argument("--seed", type=int, required=True)
    ap.add_argument("--output", required=True)
    a = ap.parse_args()
    sys.argv = ["teleop_m1.py", "--headless", "--world-model-demo",
                "--tool-tracking", "legacy",
                "--causal-output", str(Path(a.output).resolve()),
                "--causal-seed", str(a.seed),
                "--hold", "0",
                "--follower-asset", "assets/mounted_arl_so101_down_yaw_m90_candidate.usda"]
    import teleop_m1  # noqa: E402   SimulationApp 启动 + ARGS 解析（不执行 main）
    import causal_world_episode  # noqa: E402
    causal_world_episode.run = run  # 运行时钩子：不修改任何旧文件
    teleop_m1.main()
