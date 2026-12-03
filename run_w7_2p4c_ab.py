# -*- coding: utf-8 -*-
"""run_w7_2p4c_ab.py -- Demon-A/B 对照批量：②⑥⑦⑧ 上跑 pexpert 或 mse 臂

S A：P 反馈专家 60Hz 基线（同 seeds 同判据：②5101–5110，⑥⑦⑧ 5111–5120）。
S B：同容量 MSE 回归模型（models_mse.npz）同 seeds 同判据。
- 任务/判据由 w7_2p4c_tasks.run 提供（track = ② clean；wind/payload/act =
  ⑥⑦⑧，onset 档 wind 1.0 / payload 30 / act 0.85，与 2.4c 冻结档一致）。
- 输出：results/w7_2p4c_suite/ab_{arm}/{t2,t6,t7,t8}/seed_*/（拒绝覆盖）；
  聚合 result.json（各任务 success + mean RMS；判据不变）。
"""
import argparse
import hashlib
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "results" / "w7_2p4c_suite"
TASKS = [("t2", "track", None, None, [5101, 5102, 5103, 5104, 5105,
                                      5106, 5107, 5108, 5109, 5110]),
         ("t6", "wind", 1.0, None, list(range(5111, 5121))),
         ("t7", "payload", 30.0, None, list(range(5111, 5121))),
         ("t8", "act", 0.85, None, list(range(5111, 5121)))]


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--arm", required=True, choices=["pexpert", "mse"])
    ap.add_argument("--model", default=None)
    a = ap.parse_args()
    out_dir = OUT / ("ab_" + a.arm)
    model = a.model if a.arm == "mse" else None
    if model is None and a.arm == "mse":
        model = str(OUT / "models_mse.npz")
    if a.arm == "mse":
        assert Path(model).exists(), "model 不存在: " + model
    for task_id, task, level, _, seeds in TASKS:
        for seed in seeds:
            folder = out_dir / task_id / ("seed_%d" % seed)
            folder.mkdir(parents=True, exist_ok=True)
            if (folder / "summary.json").exists():
                raise RuntimeError("Refusing overwrite: " + str(folder))
            cmd = [sys.executable, "-u", "-X", "utf8", "teleop_m1.py",
                   "--headless", "--w7-2p4c-task", task,
                   "--w7-2p4c-arm", "corrector" if a.arm == "mse" else a.arm,
                   "--w7-2p4c-seed", str(seed),
                   "--w7-2p4c-output", str(folder),
                   "--w7-2p4c-model", str(model),
                   "--follower-asset",
                   "assets/mounted_arl_so101_down_yaw_m90_candidate.usda",
                   "--hold", "0"]
            if level is not None:
                cmd += ["--w7-2p4c-level", str(level)]
            (folder / "command.json").write_text(json.dumps(cmd, indent=2),
                                                 encoding="utf-8")
            with (folder / "console.log").open("w", encoding="utf-8") as log:
                r = subprocess.run(cmd, cwd=ROOT, stdout=log,
                                   stderr=subprocess.STDOUT, timeout=1800)
            ok = (folder / "summary.json").exists()
            print(json.dumps(dict(arm=a.arm, task=task_id, seed=seed,
                                  exit=r.returncode, complete=ok)), flush=True)
            if r.returncode != 0 or not ok:
                raise RuntimeError("%s %s seed %d failed" % (a.arm, task_id, seed))
    per_task = {}
    for task_id, task, level, _, seeds in TASKS:
        rows = {}
        for seed in seeds:
            s = json.loads((out_dir / task_id / ("seed_%d" % seed) / "summary.json")
                           .read_text(encoding="utf-8"))
            rows[str(seed)] = dict(pass_=s["pass_"],
                                   joint_rms_post_rad=s["joint_rms_post_rad"],
                                   joint_rms_rad=s["joint_rms_rad"],
                                   body_pos_dev_mm=s["body_pos_dev_mm"],
                                   attitude_dev_deg=s["attitude_dev_deg"],
                                   dpk_N=s["dpk_N"], abort=s["abort"])
        n_pass = sum(rows[str(s)]["pass_"] for s in seeds)
        rms_post = [rows[str(s)]["joint_rms_post_rad"] for s in seeds]
        per_task[task_id] = dict(success="%d/10" % n_pass,
                                 success_rate=n_pass / 10,
                                 mean_rms_post_rad=sum(rms_post) / len(rms_post),
                                 per_trial=rows)
    result = dict(task="Demon A/B: %s on ②⑥⑦⑧ (same seeds/criteria)" % a.arm,
                  created="2026-11-07", arm=a.arm, per_task=per_task,
                  criteria="frozen 2.4c task criteria (unchanged)",
                  assets=dict(model=model if a.arm == "mse" else None,
                              model_sha256=(sha256_file(model)
                                            if a.arm == "mse" and Path(model).exists()
                                            else None),
                              model_note=("P-expert arm uses no learned model "
                                          "(per-frame P feedback clip(tgt,+-0.02))"
                                          if a.arm == "pexpert" else None),
                              tasks_module_sha256=sha256_file(ROOT / "w7_2p4c_tasks.py"),
                              teleop_sha256=sha256_file(ROOT / "teleop_m1.py")),
                  honesty="P-expert = per-frame clip(tgt,+-0.02) with servo; "
                          "mse arm = same-capacity MLP trained with plain MSE")
    (out_dir / "result.json").write_text(json.dumps(result, ensure_ascii=False,
                                                    indent=2), encoding="utf-8")
    print(json.dumps({k: {kk: v[kk] for kk in ("success", "mean_rms_post_rad")}
                      for k, v in per_task.items()}, ensure_ascii=False),
          flush=True)
    print("### DONE", flush=True)


if __name__ == "__main__":
    main()
