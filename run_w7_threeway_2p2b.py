# -*- coding: utf-8 -*-
"""run_w7_threeway_2p2b.py -- 2.2b 三对照批量 runner（重训修正器后重跑，协议先行）

协议：results/w7_threeway_2p2b/protocol.md（预注册冻结）。
3 臂 × 10 trials（seeds 5101-5110，同 2.2），headless，E2 同 flags（90° 资产 +
hover v3 + legacy tool tracking，自由悬停无接触）。拒绝覆盖：summary.json 已存在
即报错。全部完成后聚合 result.json（新 schema：三臂成功率 + 延迟对照表 +
2.2/2.1/旧 W7 冻结对照行 + 门槛 + 资产 SHA）。
"""
import hashlib
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "results" / "w7_threeway_2p2b"
SEEDS = [5101, 5102, 5103, 5104, 5105, 5106, 5107, 5108, 5109, 5110]
ARMS = ["causal", "learned", "noise"]


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def main():
    proto = OUT / "protocol.md"
    assert proto.exists(), "protocol.md 必须先预注册"
    models = OUT / "models.npz"
    assert models.exists(), "models.npz 不存在（先跑 w7_2p2b_train.py）"
    for arm in ARMS:
        for seed in SEEDS:
            folder = OUT / arm / ("seed_%d" % seed)
            folder.mkdir(parents=True, exist_ok=True)
            if (folder / "summary.json").exists():
                raise RuntimeError("Refusing overwrite: " + str(folder))
            cmd = [sys.executable, "-u", "-X", "utf8", "teleop_m1.py", "--headless",
                   "--w7-2p2b", "--w7-2p2b-eval-arm", arm, "--w7-2p2b-eval-seed",
                   str(seed), "--w7-2p2b-eval-output", str(folder),
                   "--follower-asset",
                   "assets/mounted_arl_so101_down_yaw_m90_candidate.usda",
                   "--hold", "0"]
            (folder / "command.json").write_text(json.dumps(cmd, indent=2),
                                                 encoding="utf-8")
            with (folder / "console.log").open("w", encoding="utf-8") as log:
                r = subprocess.run(cmd, cwd=ROOT, stdout=log,
                                   stderr=subprocess.STDOUT, timeout=1800)
            print(json.dumps(dict(arm=arm, seed=seed, exit=r.returncode,
                                  complete=(folder / "summary.json").exists())),
                  flush=True)

    # ---- 聚合对照表（result.json，新 schema + 资产 SHA）----
    rows = {}
    for arm in ARMS:
        rows[arm] = {}
        for seed in SEEDS:
            folder = OUT / arm / ("seed_%d" % seed)
            s = json.loads((folder / "summary.json").read_text(encoding="utf-8"))
            rows[arm][str(seed)] = dict(
                pass_=s["pass_"], joint_rms_rad=s["joint_rms_rad"],
                joint_max_rad=s["joint_max_rad"], body_pos_dev_mm=s["body_pos_dev_mm"],
                attitude_dev_deg=s["attitude_dev_deg"], dpk_N=s["dpk_N"],
                lat_p50_ms=s["latency_chunk_ms_p50"],
                lat_p95_ms=s["latency_chunk_ms_p95"], abort=s["abort"])
    agg = {}
    for arm in ARMS:
        su = [rows[arm][str(s)]["pass_"] for s in SEEDS]
        lat50 = [rows[arm][str(s)]["lat_p50_ms"] for s in SEEDS]
        lat95 = [rows[arm][str(s)]["lat_p95_ms"] for s in SEEDS]
        agg[arm] = dict(success="%d/%d" % (sum(su), len(su)),
                        success_rate=sum(su) / len(su),
                        lat_p50_ms_mean=sum(lat50) / len(lat50),
                        lat_p95_ms_mean=sum(lat95) / len(lat95),
                        lat_p95_ms_max=max(lat95))
    sc, sl, sn = (agg[a]["success_rate"] for a in ARMS)
    gate1 = sc >= sl
    gate2 = sl > sn
    gate3 = all(agg[a]["lat_p95_ms_max"] <= 140 for a in ARMS)
    frozen_2p2 = json.loads((ROOT / "results/w7_threeway_2p2/result.json")
                            .read_text(encoding="utf-8"))["agg"]
    frozen_2p1 = json.loads((ROOT / "results/w7_oswam_2p1/result.json")
                            .read_text(encoding="utf-8"))
    result = dict(
        task="2.2b three-way comparison after corrector retrain (causal/learned/noise)",
        created="2026-11-07",
        only_change_vs_2p2=("shared corrector retrained on 2.2b live closed-loop corpus "
                            "(user authorization 2026-11-07); prior / E2 operator / "
                            "upstream core frozen; eval seeds, trajectories, criteria "
                            "unchanged; normalization stats recomputed on 2.2b train "
                            "split with frozen prior re-expressed exactly (affine)"),
        per_trial=rows, agg=agg,
        gates=dict(success_causal_ge_learned=gate1, success_learned_gt_noise=gate2,
                   latency_40_140_same_order=gate3,
                   pass_=bool(gate1 and gate2 and gate3)),
        criteria=dict(joint_rms_max=0.004, joint_max_max=0.01,
                      body_dev_mm_max=20, att_deg_max=3, dpk_N_max=4),
        assets=dict(models_npz_sha256=sha256_file(models),
                    models_meta=json.loads((OUT / "models.meta.json")
                                           .read_text(encoding="utf-8")),
                    batch_script_sha256=sha256_file(__file__),
                    runner_script_sha256=sha256_file(ROOT / "w7_2p2b_runner.py"),
                    train_script_sha256=sha256_file(ROOT / "w7_2p2b_train.py"),
                    teleop_sha256=sha256_file(ROOT / "teleop_m1.py"),
                    corpus_protocol="results/w7_2p2b_corpus/protocol.json (frozen)"),
        frozen_reference=dict(
            w7_old="causal 0.695 / learned 0.799 / noise 0.816 (per-prior corrector, frozen)",
            w7_2p1=dict(causal=frozen_2p1.get("causal"), learned=frozen_2p1.get("learned"),
                        noise=frozen_2p1.get("noise"),
                        note="shared corrector on E2 corpus, frozen; not to be rewritten"),
            w7_2p2=dict(agg=frozen_2p2,
                        note="shared corrector on E2 corpus, closed loop 0/10 x3, frozen; "
                             "reference row only, not to be rewritten")),
        honesty=("sim-only success rate; chunk generation CPU p50/p95 per arm "
                 "(literature latencies are GPU, not comparable); noise arm carries "
                 "sigma_r residual noise by recipe; old results frozen as reference rows; "
                 "negative results recorded as-is"))
    (OUT / "result.json").write_text(json.dumps(result, ensure_ascii=False, indent=2),
                                     encoding="utf-8")
    print(json.dumps(dict(agg=agg, gates=result["gates"]), ensure_ascii=False), flush=True)
    print("### DONE", flush=True)


if __name__ == "__main__":
    main()
