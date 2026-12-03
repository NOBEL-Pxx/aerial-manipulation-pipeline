# -*- coding: utf-8 -*-
"""run_w7_2p4b_eval_retrain.py -- 0° 重训模型（R/M 臂）的四门评测

protocol：results/w7_2p4b_60hz_0deg_retrain/protocol.md
setup 与 0° 基线（results/w7_2p4b_60hz_0deg/）逐项一致：同资产 B2E29F74…、seeds 5101–5110 评测、
5325–5327 恢复、双臂 stoch/det、t=0 前 2 帧豁免；唯一差异 = 模型。
"""
import argparse
import hashlib
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
ASSET = "assets/mounted_arl_so101_down_axis_x_candidate.usda"
SEEDS = [5101, 5102, 5103, 5104, 5105, 5106, 5107, 5108, 5109, 5110]
RECOVERY_SEEDS = [5325, 5326, 5327]
ARMS = [("stoch", "S: stochastic z=sigma*eps (recipe reference)"),
        ("det", "D: deterministic z=0 (primary criterion arm)")]
B0 = ROOT / "results" / "w7_2p4b_60hz_0deg" / "result.json"


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def run_trial(model, arm, seed, folder, inject=False):
    folder.mkdir(parents=True, exist_ok=True)
    if (folder / "summary.json").exists():
        raise RuntimeError("Refusing overwrite: " + str(folder))
    cmd = [sys.executable, "-u", "-X", "utf8", "teleop_m1.py", "--headless",
           "--w7-2p4b-eval", "--w7-2p4b-eval-seed", str(seed),
           "--w7-2p4b-eval-output", str(folder),
           "--w7-2p4b-eval-model", str(model),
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
    ap = argparse.ArgumentParser()
    ap.add_argument("--tag", required=True)
    ap.add_argument("--model", required=True)
    ap.add_argument("--out-dir", required=True)
    args = ap.parse_args()
    out = Path(args.out_dir)
    model = Path(args.model)
    assert model.exists(), "model missing: " + str(model)
    if (out / "result.json").exists():
        raise SystemExit("refuse overwrite: " + str(out / "result.json"))

    for arm, _desc in ARMS:
        for seed in SEEDS:
            run_trial(model, arm, seed, out / "eval" / arm / ("seed_%d" % seed))
        for seed in RECOVERY_SEEDS:
            run_trial(model, arm, seed, out / "recovery" / arm / ("seed_%d" % seed),
                      inject=True)

    def load_rows(arm):
        rows, recs = {}, {}
        for seed in SEEDS:
            s = json.loads((out / "eval" / arm / ("seed_%d" % seed) / "summary.json")
                           .read_text(encoding="utf-8"))
            rows[str(seed)] = dict(pass_=s["pass_"], joint_rms_rad=s["joint_rms_rad"],
                                   joint_max_rad=s["joint_max_rad"],
                                   joint_max_rad_full=s.get("joint_max_rad_full"),
                                   body_pos_dev_mm=s["body_pos_dev_mm"],
                                   attitude_dev_deg=s["attitude_dev_deg"],
                                   dpk_N=s["dpk_N"], lat_p50_ms=s["latency_plan_ms_p50"],
                                   lat_p95_ms=s["latency_plan_ms_p95"], abort=s["abort"])
        for seed in RECOVERY_SEEDS:
            s = json.loads((out / "recovery" / arm / ("seed_%d" % seed) / "summary.json")
                           .read_text(encoding="utf-8"))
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
    meta = json.loads((model.parent / (model.stem + ".meta.json")).read_text(encoding="utf-8")) \
        if (model.parent / (model.stem + ".meta.json")).exists() else {}
    b0 = json.loads(B0.read_text(encoding="utf-8")) if B0.exists() else {}
    result = dict(
        task="0deg retrain evaluation (%s) on the 0deg 2.4b block, four gates unchanged" % args.tag,
        created="2026-11-08",
        protocol="results/w7_2p4b_60hz_0deg_retrain/protocol.md",
        tag=args.tag,
        training=dict(model=str(model.relative_to(ROOT)).replace("\\", "/"),
                      model_sha256=sha256_file(model),
                      corpora=meta.get("corpora"), val=meta.get("val"), held=meta.get("held"),
                      n_train_windows=meta.get("n_train_windows"),
                      report=meta.get("report"), deviation=meta.get("deviation"),
                      base_trainer_sha256=meta.get("provenance", {}).get("base_trainer_sha256")),
        agg=agg,
        gates=dict(mean_rms_le_0p002=bool(gate1), pass_ge_8_10=bool(gate2),
                   latency_p95_le_140ms=bool(gate3), recover_ge_2_3=bool(gate4),
                   pass_=bool(gate1 and gate2 and gate3 and gate4),
                   arm="D (deterministic z=0)"),
        criteria=dict(joint_rms_max=0.004, joint_max_max=0.01,
                      body_dev_mm_max=20, att_deg_max=3, dpk_N_max=4,
                      max_evaluated="t>=2 frames (t0 transient exemption, preregistered)",
                      gate1="mean RMS <= 0.002", gate2="full criteria pass >= 8/10",
                      gate4="recovery success >= 2/3"),
        baseline_B0=dict(source="results/w7_2p4b_60hz_0deg/result.json (frozen)",
                         gates=b0.get("gates"),
                         agg_D={k: v for k, v in (b0.get("agg", {}).get("det") or {}).items()
                                if k not in ("per_trial", "recovery")}),
        assets=dict(follower_asset=ASSET, follower_asset_sha256=sha256_file(ROOT / ASSET),
                    eval_runner_sha256=sha256_file(Path(__file__)),
                    teleop_sha256=sha256_file(ROOT / "teleop_m1.py")),
        honesty=("same setup as the 0deg baseline block (asset/seeds/arms/t0 exemption); "
                 "only the model changed; no seed/arm swapping; failure recorded as measured"))
    (out / "result.json").write_text(json.dumps(result, ensure_ascii=False, indent=2),
                                     encoding="utf-8")
    print(json.dumps(dict(tag=args.tag, gates=result["gates"],
                          agg={a: {k: v for k, v in agg[a].items()
                                   if k not in ("per_trial", "recovery")} for a, _ in ARMS}),
                     ensure_ascii=False), flush=True)
    print("### DONE", flush=True)


if __name__ == "__main__":
    main()
