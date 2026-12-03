# -*- coding: utf-8 -*-
"""run_w5_table1_ff.py -- 表 1 三臂前馈对照（protocol: results/w5_table1_ff/protocol.md）

三臂：none / manual / graph × seeds 5101-5110，判据与 2.4b 同口径。
输出：results/w5_table1_ff/eval/{arm}/seed_*/；聚合 result.json。拒绝覆盖。
"""
import argparse
import hashlib
import json
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "results" / "w5_table1_ff"
E2 = ROOT / "results" / "w7_2p4_corr" / "models_r3.npz"
ASSET = "assets/mounted_arl_so101_down_yaw_m90_candidate.usda"
ARMS = ("none", "manual", "graph")
SEEDS = list(range(5101, 5111))


def sha256_file(p):
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for c in iter(lambda: f.read(1 << 20), b""):
            h.update(c)
    return h.hexdigest()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--retries", type=int, default=2)
    ap.add_argument("--timeout", type=float, default=900.0)
    ap.add_argument("--resume", action="store_true")
    a = ap.parse_args()
    if not (ROOT / "results" / "w5_table1_ff" / "protocol.md").exists():
        raise RuntimeError("protocol 必须先落盘")
    progress = OUT / "progress.jsonl"

    def note(rec):
        line = json.dumps(rec, ensure_ascii=False)
        print(line, flush=True)
        with progress.open("a", encoding="utf-8") as fh:
            fh.write(line + "\n")

    for arm in ARMS:
        for seed in SEEDS:
            folder = OUT / "eval" / arm / ("seed_%d" % seed)
            if (folder / "summary.json").exists():
                if a.resume:
                    note(dict(arm=arm, seed=seed, skipped=True))
                    continue
                raise RuntimeError("Refusing overwrite: " + str(folder))
            if a.resume and folder.exists() and any(folder.iterdir()):
                stamp = time.strftime("%Y%m%d_%H%M%S")
                target = folder.with_name(folder.name + "__incomplete_" + stamp)
                try:
                    folder.rename(target)
                except OSError:
                    folder = target
            folder.mkdir(parents=True, exist_ok=True)
            cmd = [sys.executable, "-u", "-X", "utf8", "teleop_m1.py",
                   "--headless", "--w7-2p4b-eval",
                   "--w7-2p4b-eval-seed", str(seed),
                   "--w7-2p4b-eval-output", str(folder),
                   "--w7-2p4b-eval-model", str(E2),
                   "--w7-2p4b-arm", "det",
                   "--w7-ff-mode", arm,
                   "--follower-asset", ASSET, "--hold", "0"]
            ok, code = False, None
            for attempt in range(1, a.retries + 2):
                if attempt > 1:
                    stamp = time.strftime("%Y%m%d_%H%M%S")
                    target = folder.with_name(folder.name + "__attempt%d_%s" % (attempt - 1, stamp))
                    try:
                        folder.rename(target)
                    except OSError:
                        folder = folder.with_name(folder.name + "__run%d_%s" % (attempt, stamp))
                    folder.mkdir(parents=True, exist_ok=True)
                    time.sleep(3.0)
                (folder / "command.json").write_text(json.dumps(cmd, indent=2),
                                                     encoding="utf-8")
                with (folder / "console.log").open("w", encoding="utf-8") as log:
                    try:
                        r = subprocess.run(cmd, cwd=ROOT, stdout=log,
                                           stderr=subprocess.STDOUT, timeout=a.timeout)
                        code = r.returncode
                    except subprocess.TimeoutExpired:
                        code = -9
                ok = code == 0 and (folder / "summary.json").exists()
                note(dict(arm=arm, seed=seed, attempt=attempt, exit=code, complete=ok))
                if ok:
                    break
            if not ok:
                raise RuntimeError("table1 %s seed %d failed" % (arm, seed))

    result = dict(task="Table 1: three-arm feedforward comparison (2.4b criteria)",
                  protocol="results/w5_table1_ff/protocol.md",
                  arms={}, assets=dict(
                      teleop_sha256=sha256_file(ROOT / "teleop_m1.py"),
                      graph_ff_sha256=sha256_file(ROOT / "graph_ff.py"),
                      edges_sha256=sha256_file(OUT / "graph_ff_edges.npz"),
                      model_sha256=sha256_file(E2)))
    for arm in ARMS:
        rows = []
        for seed in SEEDS:
            p = OUT / "eval" / arm / ("seed_%d" % seed) / "summary.json"
            if p.exists():
                rows.append(json.loads(p.read_text(encoding="utf-8")))
        n = len(rows)
        k = sum(1 for r in rows if r["pass_"])
        result["arms"][arm] = dict(
            n=n, k_pass=k, success="%d/%d" % (k, n),
            mean_joint_rms_rad=(sum(r["joint_rms_rad"] for r in rows) / n) if n else None,
            mean_body_pos_dev_mm=(sum(r["body_pos_dev_mm"] for r in rows) / n) if n else None,
            mean_attitude_dev_deg=(sum(r["attitude_dev_deg"] for r in rows) / n) if n else None,
            mean_dpk_N=(sum(r["dpk_N"] for r in rows) / n) if n else None,
            per_seed={str(s): dict(pass_=r["pass_"], rms=r["joint_rms_rad"],
                                   dpk=r["dpk_N"], body=r["body_pos_dev_mm"])
                      for s, r in zip(SEEDS, rows)})
    g = result["arms"]["graph"]
    m = result["arms"]["manual"]
    decision = dict(
        graph_pass_ge_manual=g["k_pass"] >= m["k_pass"],
        graph_rms_le_1p05_manual=(g["mean_joint_rms_rad"] <= 1.05 * m["mean_joint_rms_rad"]),
        graph_dpk_le_4N=(g["mean_dpk_N"] <= 4.0),
    )
    decision["contribution1_has_gain"] = all(decision.values())
    result["decision"] = decision
    result["honesty"] = ("图是闭环响应模型；graph 臂 = 图预测 CoM 前馈替代手工实测 CoM，"
                         "同一注入点、同一分配器；若 graph 不如 manual，贡献① 无增益，如实记负。")
    (OUT / "result.json").write_text(json.dumps(result, ensure_ascii=False, indent=2),
                                     encoding="utf-8")
    print(json.dumps(dict(arms={a: dict(success=v["success"],
                                        rms=v["mean_joint_rms_rad"],
                                        dpk=v["mean_dpk_N"])
                               for a, v in result["arms"].items()},
                          decision=decision), ensure_ascii=False, indent=1))
    print("### DONE")


if __name__ == "__main__":
    main()
