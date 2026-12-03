# -*- coding: utf-8 -*-
"""run_w7_2p4c_0deg_rest.py -- 2.4c 剩余档 ④⑥⑦⑧ · 0° 构型

protocol：results/w7_2p4c_0deg/protocol_2p4c_0deg_rest.md（预注册）
- ④ place：seeds 5121–5130，corrector 单臂（90° 的 t4 也只有 corrector，不造无对照行）
- ⑥⑦⑧：seeds 5111–5120，wind 1.0 / payload 30 g / act 0.85（t=120 onset），corrector + baseline
命令形状与 90° 的 run_w7_2p4c_manip.py / run_w7_2p4c_disturbance.py 逐字同，只换资产与模型。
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
MANIP_SEEDS = [5121, 5122, 5123, 5124, 5125, 5126, 5127, 5128, 5129, 5130]
DIST_SEEDS = [5111, 5112, 5113, 5114, 5115, 5116, 5117, 5118, 5119, 5120]
DIST_TASKS = {"t6": ("wind", 1.0), "t7": ("payload", 30.0), "t8": ("act", 0.85)}


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def run_place(model, seed, folder):
    # 修订 2（2026-11-08）：补 A 配置的两个抓取相参数（此前缺 --grasp-close，导致 τ≈0.050 中止）
    cmd = [sys.executable, "-u", "-X", "utf8", "teleop_m1.py", "--headless",
           "--w7-2p4c-task", "place", "--w7-2p4c-place",
           "--physical-grasp", "--grip-adaptive", "--hover-controller", "v3",
           "--grasp-close", "0.85", "--grip-center-depth", "0.08",
           "--follower-asset", ASSET,
           "--w7-2p4c-seed", str(seed),
           "--grasp-seed", str(seed), "--grasp-jitter", ".003",
           "--w7-2p4c-output", str(folder),
           "--w7-2p4c-model", str(model), "--hold", "0"]
    return cmd


def run_place_v2(model, seed, folder):
    # 二版控制律：--w7-2p4c-place-v2 走 w7_2p4c_place_v2.run；抓取相仍是 1.7 A 配置
    cmd = run_place(model, seed, folder)
    cmd.append("--w7-2p4c-place-v2")
    return cmd


def run_dist(model, task, level, arm, seed, folder):
    # 修订 2（2026-11-08）：补 --follower-asset（此前默认回 yaw90 资产）与 --w7-2p4c-level
    # （此前默认 2.0 m/s，超协议档位）
    cmd = [sys.executable, "-u", "-X", "utf8", "teleop_m1.py", "--headless",
           "--w7-2p4c-task", task, "--w7-2p4c-arm", arm,
           "--w7-2p4c-seed", str(seed),
           "--w7-2p4c-level", str(level),
           "--w7-2p4c-output", str(folder),
           "--w7-2p4c-model", str(model), "--hold", "0",
           "--follower-asset", ASSET]
    return cmd


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", default=str(MODEL))
    ap.add_argument("--tasks", default="t4,t6,t7,t8")
    ap.add_argument("--arms-dist", default="corrector,baseline")
    ap.add_argument("--out-root", default=str(ROOT / "results" / "w7_2p4c_0deg_rerun"),
                    help="修订 2：重跑输出根目录（默认新目录，拒绝覆盖）")
    ap.add_argument("--dry-run", action="store_true", help="只打印拼好的命令行，不跑仿真")
    ap.add_argument("--aggregate-only", action="store_true",
                    help="跳过采集，只从 out-root 已有 summary 聚合写 result.json")
    ap.add_argument("--place-v2", action="store_true",
                    help="④ 用二版控制律（--w7-2p4c-place-v2），protocol w7_2p4c_0deg_place_v2")
    a = ap.parse_args()
    model = Path(a.model)
    out_root = Path(a.out_root)
    assert (OUT / "protocol_2p4c_0deg_rest.md").exists(), "protocol 必须先落盘"
    assert model.exists(), "model 不存在: " + str(model)
    only = set(a.tasks.split(","))
    dist_arms = [x for x in a.arms_dist.split(",") if x]

    jobs = []          # (task_id, arm, seed, folder, cmdbuilder)
    if "t4" in only:
        for seed in MANIP_SEEDS:
            folder = out_root / "t4" / "corrector" / ("seed_%d" % seed)
            jobs.append(("t4", "corrector", seed, folder,
                         "place_v2" if a.place_v2 else "place"))
    for tid, (task, level) in DIST_TASKS.items():
        if tid not in only:
            continue
        for arm in dist_arms:
            for seed in DIST_SEEDS:
                folder = out_root / tid / arm / ("seed_%d" % seed)
                jobs.append((tid, arm, seed, folder, ("dist", task, level)))

    for tid, arm, seed, folder, spec in jobs:
        if a.aggregate_only:
            break
        if a.dry_run:
            # 每个 (task, arm) 只打第一条，供 Chief 逐字核对
            seen = getattr(main, "_seen", set())
            key = (tid, arm)
            if key not in seen:
                seen.add(key)
                main._seen = seen
                cmd = run_place_v2(model, seed, folder) if spec == "place_v2" \
                    else run_place(model, seed, folder)
                print(json.dumps(dict(task=tid, arm=arm, seed=seed, cmd=cmd),
                                 ensure_ascii=False), flush=True)
            continue
        folder.mkdir(parents=True, exist_ok=True)
        if (folder / "summary.json").exists():
            raise RuntimeError("Refusing overwrite: " + str(folder))
        if spec == "place":
            cmd = run_place(model, seed, folder)
        elif spec == "place_v2":
            cmd = run_place_v2(model, seed, folder)
        else:
            _, task, level = spec
            cmd = run_dist(model, task, level, arm, seed, folder)
        (folder / "command.json").write_text(json.dumps(cmd, indent=2), encoding="utf-8")
        with (folder / "console.log").open("w", encoding="utf-8") as log:
            r = subprocess.run(cmd, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT,
                               timeout=2400)
        ok = (folder / "summary.json").exists()
        print(json.dumps(dict(task=tid, arm=arm, seed=seed, exit=r.returncode,
                              complete=ok)), flush=True)
        if r.returncode != 0 or not ok:
            raise RuntimeError("%s %s seed %d failed" % (tid, arm, seed))

    if a.dry_run:
        print("### DRY-RUN ONLY (no sim launched)", flush=True)
        return

    # ---- 逐档聚合 ----
    for tid in ["t4", "t6", "t7", "t8"]:
        if tid not in only:
            continue
        arms = ["corrector"] if tid == "t4" else dist_arms
        agg, per = {}, []
        for arm in arms:
            seeds = MANIP_SEEDS if tid == "t4" else DIST_SEEDS
            rows = []
            for seed in seeds:
                p = out_root / tid / arm / ("seed_%d" % seed) / "summary.json"
                rows.append(json.loads(p.read_text(encoding="utf-8")))
            per.extend(dict(arm=arm, seed=s, summary=r) for s, r in zip(seeds, rows))
            if tid == "t4":
                agg[arm] = dict(
                    success="%d/%d" % (sum(1 for r in rows if r.get("pass_")), len(rows)),
                    transport_rms_max=max((r.get("transport_rms_rad") or 0) for r in rows),
                    landed="%d/%d" % (sum(1 for r in rows if r.get("landed_on_post2")), len(rows)),
                    verify_ok_frames_min=min((r.get("verify_ok_frames") or 0) for r in rows),
                    n_abort=sum(1 for r in rows if r.get("abort")))
            else:
                agg[arm] = dict(
                    success="%d/%d" % (sum(1 for r in rows if r.get("pass_")), len(rows)),
                    rms_post_max=max((r.get("joint_rms_post_rad") or 0) for r in rows),
                    body_max_mm=max((r.get("body_pos_dev_mm") or 0) for r in rows),
                    att_max_deg=max((r.get("attitude_dev_deg") or 0) for r in rows),
                    dpk_max_N=max((r.get("dpk_N") or 0) for r in rows),
                    n_abort=sum(1 for r in rows if r.get("abort")))
        result = dict(
            task="2.4c %s on 0deg configuration (R_full corrector; criteria verbatim)" % tid,
            created="2026-11-08",
            protocol="results/w7_2p4c_0deg/protocol_2p4c_0deg_rest.md",
            config=dict(task_id=tid, asset=ASSET, asset_sha256=sha256_file(ROOT / ASSET),
                        model=str(model.relative_to(ROOT)).replace("\\", "/"),
                        model_sha256=sha256_file(model),
                        seeds=MANIP_SEEDS if tid == "t4" else DIST_SEEDS,
                        arms=arms,
                        levels=(None if tid == "t4" else DIST_TASKS[tid][1]),
                        teleop_sha256=sha256_file(ROOT / "teleop_m1.py"),
                        runner_sha256=sha256_file(Path(__file__))),
            criteria=(dict(transport_rms_max=0.004, land_xy_tol_mm=15, land_z_tol_mm=10,
                           verify_s=2) if tid == "t4" else
                      dict(post_window="t>=180", joint_rms_post_max=0.004,
                           body_dev_mm_max=20, att_deg_max=3, dpk_N_max=4)),
            agg=agg, per_trial=per,
            reference_90deg=dict(source="results/w7_2p4c_suite/%s (frozen, read-only)" % tid,
                                 note="report-only comparison; not a criterion"),
            honesty=("same seeds/levels/criteria as the 90deg block; only asset+model changed; "
                     "t4 baseline row not created because the 90deg t4 block has none; "
                     "failures recorded as measured; no seed swapping"))
        (out_root / tid / "result.json").write_text(json.dumps(result, ensure_ascii=False, indent=2),
                                                     encoding="utf-8")
        print(tid, json.dumps(agg, ensure_ascii=False), flush=True)
    print("### DONE", flush=True)


if __name__ == "__main__":
    main()
