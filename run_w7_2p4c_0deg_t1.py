# -*- coding: utf-8 -*-
"""run_w7_2p4c_0deg_t1.py -- 2.4c ① 悬停稳定（clean + randomized）× 双臂 · 0° 构型

protocol：results/w7_2p4c_0deg/protocol.md
与 90° 的 run_w7_2p4c_hover.py **逐字同口径**（同 seeds、同扰动采样、同判据、同输出层级），
只换资产（B2E29F74…）与模型（R_full）。
"""
import argparse
import hashlib
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "results" / "w7_2p4c_0deg"
ASSET = "assets/mounted_arl_so101_down_axis_x_candidate.usda"
MODEL = ROOT / "results" / "w7_2p4b_60hz_0deg_retrain" / "models_rfull_r3.npz"
SEEDS = [5141, 5142, 5143, 5144, 5145, 5146, 5147, 5148, 5149, 5150]
ARMS = ["corrector", "baseline"]
WIND_TIERS = [0.5, 1.0, 1.5, 2.0]
PAY_TIERS = [100.0, 150.0]
ACT_TIERS = [0.85, 0.9]


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def sample_dist(seed):
    fam = seed % 3
    if fam == 0:
        return "wind", WIND_TIERS[seed % len(WIND_TIERS)]
    if fam == 1:
        return "payload", PAY_TIERS[seed % len(PAY_TIERS)]
    return "act", ACT_TIERS[seed % len(ACT_TIERS)]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", default=str(MODEL))
    ap.add_argument("--out-dir", default=str(OUT))
    ap.add_argument("--tiers", default="clean,rand")
    ap.add_argument("--arms", default="corrector,baseline")
    a = ap.parse_args()
    model = Path(a.model)
    out_dir = Path(a.out_dir)
    tiers = [t for t in a.tiers.split(",") if t]
    arms = [x for x in a.arms.split(",") if x]
    assert (OUT / "protocol.md").exists(), "protocol.md 必须先预注册"
    assert model.exists(), "model 不存在: " + str(model)

    rows = []
    for tier in tiers:
        for arm in arms:
            for seed in SEEDS:
                folder = out_dir / "t1" / tier / arm / ("seed_%d" % seed)
                folder.mkdir(parents=True, exist_ok=True)
                if (folder / "summary.json").exists():
                    raise RuntimeError("Refusing overwrite: " + str(folder))
                cmd = [sys.executable, "-u", "-X", "utf8", "teleop_m1.py",
                       "--headless", "--w7-2p4c-task", "hover",
                       "--w7-2p4c-arm", arm, "--w7-2p4c-seed", str(seed),
                       "--w7-2p4c-output", str(folder),
                       "--w7-2p4c-model", str(model),
                       "--follower-asset", ASSET, "--hold", "0"]
                dist = None
                if tier == "rand":
                    dist, lvl = sample_dist(seed)
                    cmd += ["--w7-2p4c-dist", dist, "--w7-2p4c-level", str(lvl)]
                (folder / "command.json").write_text(json.dumps(cmd, indent=2),
                                                     encoding="utf-8")
                with (folder / "console.log").open("w", encoding="utf-8") as log:
                    r = subprocess.run(cmd, cwd=ROOT, stdout=log,
                                       stderr=subprocess.STDOUT, timeout=1800)
                ok = (folder / "summary.json").exists()
                print(json.dumps(dict(tier=tier, arm=arm, seed=seed, dist=dist,
                                      exit=r.returncode, complete=ok)), flush=True)
                if r.returncode != 0 or not ok:
                    raise RuntimeError("%s %s seed %d failed" % (tier, arm, seed))
                s = json.loads((folder / "summary.json").read_text(encoding="utf-8"))
                rows.append(dict(tier=tier, arm=arm, seed=seed,
                                 dist=s.get("dist"), pass_=s.get("pass_"),
                                 body_dev_mm=s.get("body_pos_dev_mm"),
                                 attitude_dev_deg=s.get("attitude_dev_deg"),
                                 arm_rms_rad=s.get("arm_rms_rad"),
                                 dpk_N=s.get("dpk_N"), abort=s.get("abort")))

    agg = {}
    for tier in tiers:
        for arm in arms:
            sel = [x for x in rows if x["tier"] == tier and x["arm"] == arm]
            agg["%s/%s" % (tier, arm)] = dict(
                success="%d/%d" % (sum(1 for x in sel if x["pass_"]), len(sel)),
                body_max_mm=max(x["body_dev_mm"] for x in sel),
                att_max_deg=max(x["attitude_dev_deg"] for x in sel),
                arm_rms_max=max(x["arm_rms_rad"] for x in sel),
                dpk_max_N=max(x["dpk_N"] for x in sel),
                per_seed={str(x["seed"]): dict(pass_=x["pass_"],
                                               body_mm=x["body_dev_mm"],
                                               att_deg=x["attitude_dev_deg"],
                                               rms=x["arm_rms_rad"],
                                               dist=x["dist"]) for x in sel})
    result = dict(
        task="2.4c t1 hover (clean/rand) on 0deg configuration, R_full corrector",
        created="2026-11-08",
        protocol="results/w7_2p4c_0deg/protocol.md",
        config=dict(asset=ASSET, asset_sha256=sha256_file(ROOT / ASSET),
                    model=str(model.relative_to(ROOT)).replace("\\", "/"),
                    model_sha256=sha256_file(model),
                    seeds=SEEDS, arms=ARMS, tiers=tiers,
                    dist_sampling="seed%3 -> wind{0.5,1.0,1.5,2.0}/payload{100,150}g/act{0.85,0.9}",
                    teleop_sha256=sha256_file(ROOT / "teleop_m1.py"),
                    runner_sha256=sha256_file(Path(__file__))),
        criteria=dict(body_dev_mm_max=20, att_deg_max=3, dpk_N_max=4,
                      arm_rms_max=0.004, abort="none"),
        agg=agg, per_trial=rows,
        reference_90deg=dict(source="results/w7_2p4c_suite/t1/{clean,rand}/{arm} (frozen, read-only)",
                             clean_corrector="10/10", clean_baseline="10/10",
                             rand_corrector="7/10 (rms_max 0.0118)", rand_baseline="10/10"),
        honesty=("same seeds/tiers/dist sampling/criteria as the 90deg block; only asset+model changed; "
                 "baseline arm does not use the model; failures recorded as measured; "
                 "90deg numbers are report-only, not a criterion"))
    (out_dir / "result.json").write_text(json.dumps(result, ensure_ascii=False, indent=2),
                                         encoding="utf-8")
    print(json.dumps(agg, ensure_ascii=False, indent=1), flush=True)
    print("### DONE", flush=True)


if __name__ == "__main__":
    main()
