# -*- coding: utf-8 -*-
"""2.4b · 60 Hz 在线重规划 · 0° 构型重跑（单改资产，其余与 90° 版逐字一致）。

protocol：results/w7_2p4b_60hz_0deg/protocol.md（预注册）
- 评测：seeds 5101-5110 × 双臂（S stoch / D det），输出 eval/{arm}/seed_*/
- 恢复诊断：seeds 5325-5327 × 双臂，输出 recovery/{arm}/（t=180 注入 +0.03 rad）
- gate1-gate4 在 D 臂上判；S 臂作参考行如实报告
- 90° 结果（results/w7_2p4b_60hz/）只读，仅作对照，不改不重算
"""
import hashlib
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "results" / "w7_2p4b_60hz_0deg"
ASSET = "assets/mounted_arl_so101_down_axis_x_candidate.usda"
ASSET90 = "assets/mounted_arl_so101_down_yaw_m90_candidate.usda"
SEEDS = [5101, 5102, 5103, 5104, 5105, 5106, 5107, 5108, 5109, 5110]
RECOVERY_SEEDS = [5325, 5326, 5327]
ARMS = [("stoch", "S: stochastic z=sigma*eps (recipe reference)"),
        ("det", "D: deterministic z=0 (primary criterion arm)")]
MODEL = ROOT / "results" / "w7_2p4_corr" / "models_r3.npz"
REF90 = ROOT / "results" / "w7_2p4b_60hz" / "result.json"


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def run_trial(arm, seed, folder, inject=False):
    folder.mkdir(parents=True, exist_ok=True)
    if (folder / "summary.json").exists():
        raise RuntimeError("Refusing overwrite: " + str(folder))
    cmd = [sys.executable, "-u", "-X", "utf8", "teleop_m1.py", "--headless",
           "--w7-2p4b-eval", "--w7-2p4b-eval-seed", str(seed),
           "--w7-2p4b-eval-output", str(folder),
           "--w7-2p4b-eval-model", str(MODEL),
           "--w7-2p4b-arm", arm,
           "--follower-asset", ASSET,
           "--hold", "0"] + (["--w7-2p4b-inject"] if inject else [])
    (folder / "command.json").write_text(json.dumps(cmd, indent=2), encoding="utf-8")
    with (folder / "console.log").open("w", encoding="utf-8") as log:
        r = subprocess.run(cmd, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT, timeout=1800)
    ok = (folder / "summary.json").exists()
    print(json.dumps(dict(arm=arm, seed=seed, inject=inject, exit=r.returncode, complete=ok)),
          flush=True)
    if r.returncode != 0 or not ok:
        raise RuntimeError("eval %s seed %s failed" % (arm, seed))


def main():
    assert (OUT / "protocol.md").exists(), "protocol.md 必须先预注册"
    assert MODEL.exists(), "models_r3.npz 不存在"
    for arm, _desc in ARMS:
        for seed in SEEDS:
            run_trial(arm, seed, OUT / "eval" / arm / ("seed_%d" % seed))
        for seed in RECOVERY_SEEDS:
            run_trial(arm, seed, OUT / "recovery" / arm / ("seed_%d" % seed), inject=True)

    def load_rows(arm):
        rows, recs = {}, {}
        for seed in SEEDS:
            s = json.loads((OUT / "eval" / arm / ("seed_%d" % seed)
                            / "summary.json").read_text(encoding="utf-8"))
            rows[str(seed)] = dict(pass_=s["pass_"], joint_rms_rad=s["joint_rms_rad"],
                                   joint_max_rad=s["joint_max_rad"],
                                   joint_max_rad_full=s.get("joint_max_rad_full"),
                                   body_pos_dev_mm=s["body_pos_dev_mm"],
                                   attitude_dev_deg=s["attitude_dev_deg"],
                                   dpk_N=s["dpk_N"], lat_p50_ms=s["latency_plan_ms_p50"],
                                   lat_p95_ms=s["latency_plan_ms_p95"], abort=s["abort"])
        for seed in RECOVERY_SEEDS:
            s = json.loads((OUT / "recovery" / arm / ("seed_%d" % seed)
                            / "summary.json").read_text(encoding="utf-8"))
            recs[str(seed)] = dict(rms=s["joint_rms_rad"], recovery=s.get("recovery"))
        return rows, recs

    agg = {}
    for arm, desc in ARMS:
        rows, recs = load_rows(arm)
        n_pass = sum(rows[str(s)]["pass_"] for s in SEEDS)
        mean_rms = sum(rows[str(s)]["joint_rms_rad"] for s in SEEDS) / len(SEEDS)
        lat95 = [rows[str(s)]["lat_p95_ms"] for s in SEEDS]
        n_rec = sum(1 for s in RECOVERY_SEEDS
                    if recs[str(s)].get("recovery", {}).get("recover_frames") is not None)
        agg[arm] = dict(description=desc, success="%d/10" % n_pass,
                        success_rate=n_pass / 10, mean_joint_rms_rad=mean_rms,
                        lat_p50_ms_mean=sum(rows[str(s)]["lat_p50_ms"] for s in SEEDS) / 10,
                        lat_p95_ms_mean=sum(lat95) / 10, lat_p95_ms_max=max(lat95),
                        n_recover="%d/3" % n_rec, per_trial=rows, recovery=recs)
    D = agg["det"]
    gate1 = D["mean_joint_rms_rad"] <= 0.002
    gate2 = D["success_rate"] >= 0.8
    gate3 = D["lat_p95_ms_max"] <= 140
    gate4 = int(D["n_recover"].split("/")[0]) >= 2
    ref = json.loads(REF90.read_text(encoding="utf-8")) if REF90.exists() else {}
    result = dict(
        task="2.4b 60Hz online replan on 0deg configuration (single change: follower asset)",
        created="2026-11-08",
        mechanism=("same frozen r3 DAgger corrector at 60Hz per-frame replan; only change vs the "
                   "signed 90deg 2.4b block is the follower asset (axis_x_corrected, true axis 0.000374deg)"),
        agg=agg,
        gates=dict(mean_rms_le_0p002=bool(gate1), pass_ge_8_10=bool(gate2),
                   latency_p95_le_140ms=bool(gate3), recover_ge_2_3=bool(gate4),
                   pass_=bool(gate1 and gate2 and gate3 and gate4),
                   arm="D (deterministic z=0)"),
        criteria=dict(joint_rms_max=0.004, joint_max_max=0.01,
                      body_dev_mm_max=20, att_deg_max=3, dpk_N_max=4,
                      max_evaluated="t>=2 frames (t0 transient exemption, preregistered)",
                      gate1="mean RMS <= 0.002 (healthy policy 0.00071 x ~2.8)",
                      gate2="full criteria pass >= 8/10",
                      gate4="recovery success >= 2/3 (inject +0.03 rad at t=180)"),
        reference_90deg=dict(
            source="results/w7_2p4b_60hz/result.json (frozen, read-only)",
            gates=ref.get("gates"),
            agg_D={k: v for k, v in (ref.get("agg", {}).get("det") or {}).items()
                   if k not in ("per_trial", "recovery")},
            note="report-only comparison; not a criterion and not rewritten"),
        assets=dict(model_sha256=sha256_file(MODEL),
                    protocol_sha256=sha256_file(OUT / "protocol.md"),
                    eval_runner_sha256=sha256_file(Path(__file__)),
                    teleop_sha256=sha256_file(ROOT / "teleop_m1.py"),
                    follower_asset=ASSET,
                    follower_asset_sha256=sha256_file(ROOT / ASSET),
                    legacy_90deg_asset_sha256=sha256_file(ROOT / ASSET90)),
        axes=dict(gripper_axis_vs_body_x_deg=0.000374,
                  note="measured by grasp_1p7 probe on the same asset; see results/r5_yaw0/"),
        honesty=("sim-only; per-plan CPU timing; 60Hz frame budget 16.7ms; gates on D only "
                 "(preregistered, same as 90deg block); t0 exemption preregistered; "
                 "0deg numbers are NOT claimed better or worse than 90deg — only as measured; "
                 "no seed/arm swapped to chase the 90deg numbers"))
    (OUT / "result.json").write_text(json.dumps(result, ensure_ascii=False, indent=2),
                                     encoding="utf-8")
    summary_agg = {a: {k: v for k, v in agg[a].items() if k not in ("per_trial", "recovery")}
                   for a, _ in ARMS}
    print(json.dumps(dict(agg=summary_agg, gates=result["gates"]), ensure_ascii=False), flush=True)
    print("### DONE", flush=True)


if __name__ == "__main__":
    main()
