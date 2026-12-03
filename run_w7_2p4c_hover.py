# -*- coding: utf-8 -*-
"""run_w7_2p4c_hover.py -- 2.4c ①悬停稳定 批量（clean + randomized 双档 × 双臂）

协议：results/w7_2p4c_suite/protocol.md（预注册冻结）。
- clean 档：10 seeds 5141–5150（dist=none）；双臂 corrector/baseline。
- randomized 档：同 seeds，per-seed 确定性采样扰动族+档
  （seed%3 → wind{0.5,1.0,1.5,2.0}/payload{100,150}/act{0.85,0.9}，协议 §2 档内），
  扰动沉降前施加（settle 自适应）。
- 输出：results/w7_2p4c_suite/t1/{clean,rand}/{arm}/seed_*/（拒绝覆盖）；
  聚合 result.json（gate：corrector 臂每档 ≥8/10）。
"""
import hashlib
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "results" / "w7_2p4c_suite"
SEEDS = [5141, 5142, 5143, 5144, 5145, 5146, 5147, 5148, 5149, 5150]
ARMS = ["corrector", "baseline"]
WIND_TIERS = [0.5, 1.0, 1.5, 2.0]
PAY_TIERS = [100.0, 150.0]
ACT_TIERS = [0.85, 0.9]
MODEL = ROOT / "results" / "w7_2p4_corr" / "models_r3.npz"


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def sample_dist(seed):
    """per-seed 确定性采样（协议 §2 randomized 档档内）"""
    fam = seed % 3
    if fam == 0:
        return "wind", WIND_TIERS[seed % len(WIND_TIERS)]
    if fam == 1:
        return "payload", PAY_TIERS[seed % len(PAY_TIERS)]
    return "act", ACT_TIERS[seed % len(ACT_TIERS)]


def main():
    import argparse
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
                       "--follower-asset",
                       "assets/mounted_arl_so101_down_yaw_m90_candidate.usda",
                       "--hold", "0"]
                if tier == "rand":
                    dist, lvl = sample_dist(seed)
                    cmd += ["--w7-2p4c-dist", dist, "--w7-2p4c-level", str(lvl)]
                (folder / "command.json").write_text(json.dumps(cmd, indent=2),
                                                     encoding="utf-8")
                with (folder / "console.log").open("w", encoding="utf-8") as log:
                    r = subprocess.run(cmd, cwd=ROOT, stdout=log,
                                       stderr=subprocess.STDOUT, timeout=1800)
                ok = (folder / "summary.json").exists()
                print(json.dumps(dict(tier=tier, arm=arm, seed=seed,
                                      exit=r.returncode, complete=ok)), flush=True)
                if r.returncode != 0 or not ok:
                    raise RuntimeError("%s %s seed %d failed" % (tier, arm, seed))
    per_tier = {}
    for tier in tiers:
        per_arm = {}
        for arm in arms:
            rows = {}
            for seed in SEEDS:
                s = json.loads((out_dir / "t1" / tier / arm / ("seed_%d" % seed)
                                / "summary.json").read_text(encoding="utf-8"))
                rows[str(seed)] = dict(pass_=s["pass_"], arm_rms_rad=s["arm_rms_rad"],
                                       body_pos_dev_mm=s["body_pos_dev_mm"],
                                       attitude_dev_deg=s["attitude_dev_deg"],
                                       dpk_N=s["dpk_N"], dist=s["dist"], abort=s["abort"])
            per_arm[arm] = dict(success="%d/10" % sum(rows[str(s)]["pass_"]
                                                       for s in SEEDS),
                                success_rate=sum(rows[str(s)]["pass_"]
                                                 for s in SEEDS) / 10,
                                per_trial=rows)
        gate = per_arm[arms[0]]["success_rate"] >= 0.8
        per_tier[tier] = dict(arms=per_arm,
                              gate=dict(corrector_ge_8_10=bool(gate), pass_=bool(gate)))
    result = dict(task="2.4c task t1 hover (clean + randomized)",
                  created="2026-11-07", model=model.name, tiers=per_tier,
                  criteria=dict(arm_rms_max=0.004, body_dev_mm_max=20,
                                att_deg_max=3, dpk_N_max=4),
                  assets=dict(model_sha256=sha256_file(model),
                              protocol_sha256=sha256_file(OUT / "protocol.md"),
                              tasks_module_sha256=sha256_file(ROOT / "w7_2p4c_tasks.py"),
                              teleop_sha256=sha256_file(ROOT / "teleop_m1.py")),
                  honesty=("randomized tier disturbance sampled per seed from protocol "
                           "section 2 ranges, applied before settle; baseline row = no "
                           "corrector, evidence row"))
    (out_dir / "t1" / "result.json").write_text(json.dumps(result, ensure_ascii=False,
                                                           indent=2), encoding="utf-8")
    print(json.dumps({t: {a: per_tier[t]["arms"][a]["success"] for a in arms}
                      for t in per_tier}, ensure_ascii=False), flush=True)
    print("### DONE", flush=True)


if __name__ == "__main__":
    main()
