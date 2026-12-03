# -*- coding: utf-8 -*-
"""run_w7_2p4_eval.py -- 2.4 最终评测：models_r3 × seeds 5101-5110 + 恢复诊断

协议：results/w7_2p4_corr/protocol.md（预注册冻结）。
- 评测：seeds 5101-5110（同 2.2/2.2b 轨迹），模型 models_r3.npz，输出
  results/w7_2p4_corr/eval/seed_*/（拒绝覆盖）。
- 恢复诊断（报数不进门槛）：seeds 5325-5327，--w7-2p4-inject，输出
  results/w7_2p4_corr/recovery/seed_*/。
- 聚合 result.json：gate1 = 10 trials 平均 RMS ≤ 0.002；gate2 = 全判据
  通过 ≥ 8/10；gate3 = 延迟 p95 ≤ 140 ms；冻结对照行（2.2/2.2b/健康 policy）。
"""
import hashlib
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "results" / "w7_2p4_corr"
SEEDS = [5101, 5102, 5103, 5104, 5105, 5106, 5107, 5108, 5109, 5110]
RECOVERY_SEEDS = [5325, 5326, 5327]
MODEL = OUT / "models_r3.npz"


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def run_trial(extra, folder):
    folder.mkdir(parents=True, exist_ok=True)
    if (folder / "summary.json").exists():
        raise RuntimeError("Refusing overwrite: " + str(folder))
    cmd = [sys.executable, "-u", "-X", "utf8", "teleop_m1.py", "--headless",
           "--w7-2p4-eval", "--w7-2p4-eval-seed", str(extra["seed"]),
           "--w7-2p4-eval-output", str(folder),
           "--w7-2p4-eval-model", str(MODEL),
           "--follower-asset",
           "assets/mounted_arl_so101_down_yaw_m90_candidate.usda",
           "--hold", "0"] + (["--w7-2p4-inject"] if extra.get("inject") else [])
    (folder / "command.json").write_text(json.dumps(cmd, indent=2), encoding="utf-8")
    with (folder / "console.log").open("w", encoding="utf-8") as log:
        r = subprocess.run(cmd, cwd=ROOT, stdout=log,
                           stderr=subprocess.STDOUT, timeout=1800)
    ok = (folder / "summary.json").exists()
    print(json.dumps(dict(seed=extra["seed"], inject=extra.get("inject", False),
                          exit=r.returncode, complete=ok)), flush=True)
    if r.returncode != 0 or not ok:
        raise RuntimeError("eval seed %s failed" % extra["seed"])


def main():
    assert (OUT / "protocol.md").exists(), "protocol.md 必须先预注册"
    assert MODEL.exists(), "models_r3.npz 不存在（先跑三轮 DAgger）"
    for seed in SEEDS:
        run_trial(dict(seed=seed), OUT / "eval" / ("seed_%d" % seed))
    for seed in RECOVERY_SEEDS:
        run_trial(dict(seed=seed, inject=True), OUT / "recovery" / ("seed_%d" % seed))

    rows, recs = {}, {}
    for seed in SEEDS:
        s = json.loads((OUT / "eval" / ("seed_%d" % seed) / "summary.json")
                       .read_text(encoding="utf-8"))
        rows[str(seed)] = dict(pass_=s["pass_"], joint_rms_rad=s["joint_rms_rad"],
                               joint_max_rad=s["joint_max_rad"],
                               body_pos_dev_mm=s["body_pos_dev_mm"],
                               attitude_dev_deg=s["attitude_dev_deg"],
                               dpk_N=s["dpk_N"], lat_p50_ms=s["latency_chunk_ms_p50"],
                               lat_p95_ms=s["latency_chunk_ms_p95"], abort=s["abort"])
    for seed in RECOVERY_SEEDS:
        s = json.loads((OUT / "recovery" / ("seed_%d" % seed) / "summary.json")
                       .read_text(encoding="utf-8"))
        recs[str(seed)] = dict(rms=s["joint_rms_rad"], max=s["joint_max_rad"],
                               recovery=s.get("recovery"))
    n_pass = sum(rows[str(s)]["pass_"] for s in SEEDS)
    mean_rms = sum(rows[str(s)]["joint_rms_rad"] for s in SEEDS) / len(SEEDS)
    lat95 = [rows[str(s)]["lat_p95_ms"] for s in SEEDS]
    gate1 = mean_rms <= 0.002
    gate2 = n_pass >= 8
    gate3 = max(lat95) <= 140
    frozen_2p2 = json.loads((ROOT / "results/w7_threeway_2p2/result.json")
                            .read_text(encoding="utf-8"))["agg"]
    frozen_2p2b = json.loads((ROOT / "results/w7_threeway_2p2b/result.json")
                             .read_text(encoding="utf-8"))["agg"]
    result = dict(
        task="2.4 closed-loop trainable flow-matching corrector (DAgger x3, noise prior)",
        created="2026-11-07",
        mechanism=("DAgger-style rollout + expert relabel aggregation x3 rounds; "
                   "corrected root cause proven in 2.2b (training support = healthy "
                   "states only -> OOD on drift); model <=10k params, imitation not RL"),
        per_trial=rows, recovery_diag=recs,
        agg=dict(success="%d/10" % n_pass, success_rate=n_pass / 10,
                 mean_joint_rms_rad=mean_rms,
                 lat_p50_ms_mean=sum(rows[str(s)]["lat_p50_ms"] for s in SEEDS) / 10,
                 lat_p95_ms_mean=sum(lat95) / 10, lat_p95_ms_max=max(lat95)),
        gates=dict(mean_rms_le_0p002=bool(gate1), pass_ge_8_10=bool(gate2),
                   latency_40_140_same_order=bool(gate3),
                   pass_=bool(gate1 and gate2 and gate3)),
        criteria=dict(joint_rms_max=0.004, joint_max_max=0.01,
                      body_dev_mm_max=20, att_deg_max=3, dpk_N_max=4,
                      gate1="mean RMS <= 0.002 (healthy policy 0.00071 x ~2.8)",
                      gate2="full criteria pass >= 8/10"),
        frozen_reference=dict(
            healthy_policy_rms=0.00071,
            w7_2p2=frozen_2p2, w7_2p2b=frozen_2p2b,
            note="2.2/2.2b three-arm 0/10 frozen reference rows; not rewritten"),
        assets=dict(model_sha256=sha256_file(MODEL),
                    model_meta=json.loads((OUT / "models_r3.meta.json")
                                          .read_text(encoding="utf-8")),
                    protocol_sha256=sha256_file(OUT / "protocol.md"),
                    eval_runner_sha256=sha256_file(ROOT / "w7_2p4_eval.py"),
                    collect_sha256=sha256_file(ROOT / "w7_2p4_collect.py"),
                    train_sha256=sha256_file(ROOT / "w7_2p4_train.py"),
                    teleop_sha256=sha256_file(ROOT / "teleop_m1.py")),
        honesty=("sim-only; chunk generation CPU p50/p95; noise prior a=0; "
                 "recovery diag is report-only, not a gate; old results frozen"))
    (OUT / "result.json").write_text(json.dumps(result, ensure_ascii=False, indent=2),
                                     encoding="utf-8")
    print(json.dumps(dict(agg=result["agg"], gates=result["gates"],
                          recovery=recs), ensure_ascii=False), flush=True)
    print("### DONE", flush=True)


if __name__ == "__main__":
    main()
