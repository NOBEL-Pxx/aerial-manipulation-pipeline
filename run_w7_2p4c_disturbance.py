# -*- coding: utf-8 -*-
"""run_w7_2p4c_disturbance.py -- 2.4c ⑥⑦⑧ 扰动恢复批量（双臂 × 3 任务 × 10 seeds）

协议：results/w7_2p4c_suite/protocol.md（预注册冻结，修订 2 定档）。
- 任务档：wind=1.0 m/s、payload=+30 g、act=0.85（t=120 onset，修订 2）。
- 双臂：corrector（r3 确定性 z=0、60 Hz，主行）+ baseline（无修正，证据行）。
- 输出：results/w7_2p4c_suite/{t6,t7,t8}/{arm}/seed_5111..5120/（拒绝覆盖）。
- 聚合：每任务 result.json（新 schema + gates：corrector 臂 ≥8/10；baseline
  如实报告）+ 套件行。
"""
import hashlib
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "results" / "w7_2p4c_suite"
SEEDS = [5111, 5112, 5113, 5114, 5115, 5116, 5117, 5118, 5119, 5120]
TASKS = {"t6": ("wind", "wind onset t=120", 1.0),
         "t7": ("payload", "payload onset t=120", 30.0),
         "t8": ("act", "actuator gain 0.85 onset t=120", 0.85)}
ARMS = [("corrector", "r3 deterministic z=0 60Hz (main row)"),
        ("baseline", "baseline010, no corrector (evidence row)")]
MODEL = ROOT / "results" / "w7_2p4_corr" / "models_r3.npz"


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def run_trial(task_id, task, level, arm, seed, folder):
    folder.mkdir(parents=True, exist_ok=True)
    if (folder / "summary.json").exists():
        raise RuntimeError("Refusing overwrite: " + str(folder))
    cmd = [sys.executable, "-u", "-X", "utf8", "teleop_m1.py", "--headless",
           "--w7-2p4c-task", task, "--w7-2p4c-arm", arm,
           "--w7-2p4c-seed", str(seed),
           "--w7-2p4c-output", str(folder),
           "--w7-2p4c-model", str(MODEL),
           "--w7-2p4c-level", str(level),
           "--follower-asset",
           "assets/mounted_arl_so101_down_yaw_m90_candidate.usda",
           "--hold", "0"]
    (folder / "command.json").write_text(json.dumps(cmd, indent=2), encoding="utf-8")
    with (folder / "console.log").open("w", encoding="utf-8") as log:
        r = subprocess.run(cmd, cwd=ROOT, stdout=log,
                           stderr=subprocess.STDOUT, timeout=1800)
    ok = (folder / "summary.json").exists()
    print(json.dumps(dict(task=task_id, arm=arm, seed=seed, exit=r.returncode,
                          complete=ok)), flush=True)
    if r.returncode != 0 or not ok:
        raise RuntimeError("%s %s seed %d failed" % (task_id, arm, seed))


def main():
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("--only", default=None,
                    help="逗号分隔的任务子集（如 t6,t7；缺省跑全部）")
    a = ap.parse_args()
    only = set(a.only.split(",")) if a.only else None
    assert (OUT / "protocol.md").exists(), "protocol.md 必须先预注册"
    assert MODEL.exists(), "models_r3.npz 不存在"
    for task_id, (task, _desc, level) in TASKS.items():
        if only and task_id not in only:
            continue
        for arm, _a in ARMS:
            for seed in SEEDS:
                run_trial(task_id, task, level, arm, seed,
                          OUT / task_id / arm / ("seed_%d" % seed))

    results = {}
    for task_id, (task, desc, level) in TASKS.items():
        if only and task_id not in only:
            continue
        per_arm = {}
        for arm, _a in ARMS:
            rows = {}
            for seed in SEEDS:
                s = json.loads((OUT / task_id / arm / ("seed_%d" % seed)
                                / "summary.json").read_text(encoding="utf-8"))
                rows[str(seed)] = dict(pass_=s["pass_"],
                                       joint_rms_post_rad=s["joint_rms_post_rad"],
                                       joint_rms_rad=s["joint_rms_rad"],
                                       joint_max_rad=s["joint_max_rad"],
                                       body_pos_dev_mm=s["body_pos_dev_mm"],
                                       attitude_dev_deg=s["attitude_dev_deg"],
                                       dpk_N=s["dpk_N"], abort=s["abort"])
            n_pass = sum(rows[str(s)]["pass_"] for s in SEEDS)
            rms_post = [rows[str(s)]["joint_rms_post_rad"] for s in SEEDS]
            per_arm[arm] = dict(success="%d/10" % n_pass,
                                success_rate=n_pass / 10,
                                mean_rms_post_rad=sum(rms_post) / len(rms_post),
                                per_trial=rows)
        gate = per_arm["corrector"]["success_rate"] >= 0.8
        result = dict(task="2.4c task %s (%s, level %s)" % (task_id, desc, level),
                      created="2026-11-07",
                      arms=per_arm,
                      gate=dict(corrector_ge_8_10=bool(gate), pass_=bool(gate)),
                      criteria=dict(post_window="t>=180", joint_rms_post_max=0.004,
                                    body_dev_mm_max=20, att_deg_max=3, dpk_N_max=4,
                                    note="max report-only (protocol section 2/rev2)"),
                      assets=dict(model_sha256=sha256_file(MODEL),
                                  protocol_sha256=sha256_file(OUT / "protocol.md"),
                                  tasks_module_sha256=sha256_file(
                                      ROOT / "w7_2p4c_tasks.py"),
                                  teleop_sha256=sha256_file(ROOT / "teleop_m1.py")),
                      honesty=("baseline row = no corrector, arm holds home (evidence "
                               "row, not thresholded); onset levels calibrated per "
                               "protocol rev2; sweep evidence in sweep/ dir"))
        (OUT / task_id / "result.json").write_text(
            json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
        results[task_id] = dict(success=per_arm["corrector"]["success"],
                                baseline=per_arm["baseline"]["success"],
                                mean_rms_post=per_arm["corrector"]["mean_rms_post_rad"],
                                gate=bool(gate))
        print(json.dumps({task_id: results[task_id]}, ensure_ascii=False), flush=True)
    print(json.dumps(dict(suite=results), ensure_ascii=False), flush=True)
    print("### DONE", flush=True)


if __name__ == "__main__":
    main()
