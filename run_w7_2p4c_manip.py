# -*- coding: utf-8 -*-
"""run_w7_2p4c_manip.py -- 2.4c ④放置 ⑤推 批量（10 seeds each，协议先行）

协议：results/w7_2p4c_suite/protocol.md（预注册冻结）。
- ④ place：seeds 5121–5130；1.7 抓取相（逐字复用）+ 运输/下降（修正器 hold）
  + Post2 释放验证；flags 同 1.7 + --w7-2p4c-place。
- ⑤ push：seeds 5131–5140；闭合夹爪推移，flags 同 1.7 + --w7-2p4c-push。
- 输出：results/w7_2p4c_suite/{t4,t5}/seed_*/（拒绝覆盖）；聚合 result.json
  （新 schema + gates：success ≥8/10）。
"""
import hashlib
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "results" / "w7_2p4c_suite"
TASKS = {"t4": ("place", [5121, 5122, 5123, 5124, 5125, 5126, 5127, 5128, 5129, 5130],
                "--w7-2p4c-place"),
         "t5": ("push", [5131, 5132, 5133, 5134, 5135, 5136, 5137, 5138, 5139, 5140],
                "--w7-2p4c-push")}
MODEL = ROOT / "results" / "w7_2p4_corr" / "models_r3.npz"


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def main():
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", default=str(MODEL))
    ap.add_argument("--out-dir", default=str(OUT))
    ap.add_argument("--tasks", default="t4,t5")
    a = ap.parse_args()
    model = Path(a.model)
    out_dir = Path(a.out_dir)
    only = set(a.tasks.split(","))
    assert (OUT / "protocol.md").exists(), "protocol.md 必须先预注册"
    assert model.exists(), "model 不存在: " + str(model)
    for task_id, (task, seeds, scene_flag) in TASKS.items():
        if task_id not in only:
            continue
        for seed in seeds:
            folder = out_dir / task_id / ("seed_%d" % seed)
            folder.mkdir(parents=True, exist_ok=True)
            if (folder / "summary.json").exists():
                raise RuntimeError("Refusing overwrite: " + str(folder))
            cmd = [sys.executable, "-u", "-X", "utf8", "teleop_m1.py", "--headless",
                   "--w7-2p4c-task", task, scene_flag,
                   "--physical-grasp", "--grip-adaptive",
                   "--hover-controller", "v3",
                   "--follower-asset",
                   "assets/mounted_arl_so101_down_yaw_m90_candidate.usda",
                   "--w7-2p4c-seed", str(seed),
                   "--grasp-seed", str(seed), "--grasp-jitter", ".003",
                   "--w7-2p4c-output", str(folder),
                   "--w7-2p4c-model", str(model),
                   "--hold", "0"]
            (folder / "command.json").write_text(json.dumps(cmd, indent=2),
                                                 encoding="utf-8")
            with (folder / "console.log").open("w", encoding="utf-8") as log:
                r = subprocess.run(cmd, cwd=ROOT, stdout=log,
                                   stderr=subprocess.STDOUT, timeout=2400)
            ok = (folder / "summary.json").exists()
            print(json.dumps(dict(task=task_id, seed=seed, exit=r.returncode,
                                  complete=ok)), flush=True)
            if r.returncode != 0 or not ok:
                raise RuntimeError("%s seed %d failed" % (task_id, seed))
        rows = {}
        for seed in seeds:
            s = json.loads((out_dir / task_id / ("seed_%d" % seed) / "summary.json")
                           .read_text(encoding="utf-8"))
            rows[str(seed)] = s
        n_pass = sum(rows[str(s)]["pass_"] for s in seeds)
        gate = n_pass >= 8
        result = dict(task="2.4c task %s" % task_id,
                      task_name=task, created="2026-11-07", model=model.name,
                      success="%d/10" % n_pass, success_rate=n_pass / 10,
                      gate=dict(ge_8_10=bool(gate), pass_=bool(gate)),
                      per_trial=rows,
                      assets=dict(model_sha256=sha256_file(model),
                                  protocol_sha256=sha256_file(OUT / "protocol.md"),
                                  tasks_module_sha256=sha256_file(
                                      ROOT / "w7_2p4c_tasks.py"),
                                  teleop_sha256=sha256_file(ROOT / "teleop_m1.py")),
                      honesty=("grasp phase = frozen 1.7 pipeline verbatim; corrector "
                               "(60Hz) tracks hold pose during dynamic phases; "
                               "scene additions (Post2/beam) protocol-declared; robot "
                               "asset untouched"))
        (out_dir / task_id / "result.json").write_text(
            json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
        print(json.dumps(dict(task=task_id, success=result["success"],
                              gate=bool(gate)), ensure_ascii=False), flush=True)
    print("### DONE", flush=True)


if __name__ == "__main__":
    main()
