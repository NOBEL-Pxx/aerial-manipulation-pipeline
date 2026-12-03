# -*- coding: utf-8 -*-
"""run_w7_2p4c_phasegate.py -- 相位分工验证（protocol: ab_phasegate/protocol.md）

臂：phasegate（hold/运输/下降=P 专家，tracking/approach/扰动=修正器）、
    pexpert（仅 ① hold 相用专家，附加验证据）。
任务/种子/判据逐字沿用 2.4c 冻结口径；输出新目录，拒绝覆盖；--resume 只跳过已完成。
"""
import argparse
import hashlib
import json
import math
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent
SUITE = ROOT / "results" / "w7_2p4c_suite"
OUT = SUITE / "ab_phasegate"

TASKS = {
    "t1": dict(task="hover", seeds=list(range(5101, 5111)),
               model="models_r3f2.npz", extra=[]),
    # 2.4c rand 档同参数（dist/level 按 seed 轮换，见 RAND_TIER）
    "t1_rand": dict(task="hover", seeds=list(range(5141, 5151)),
                    model="models_r3f2.npz", extra=[], rand=True),
    "t2": dict(task="track", seeds=list(range(5101, 5131)),
               model="models_r3f2.npz", extra=[]),
    "t4": dict(task="place", seeds=list(range(5121, 5131)),
               model="models_r3f2.npz",
               extra=["--w7-2p4c-place", "--physical-grasp", "--grip-adaptive",
                      "--hover-controller", "v3", "--grasp-jitter", ".003"]),
    "t6": dict(task="wind", seeds=list(range(5111, 5141)),
               model="models_r3f2.npz", extra=[], level=1.0),
    "t7": dict(task="payload", seeds=list(range(5111, 5141)),
               model="models_r3f2.npz", extra=[], level=30.0),
    "t8": dict(task="act", seeds=list(range(5111, 5141)),
               model="models_r3f2.npz", extra=[], level=0.85),
}

# 2.4c ① rand 档：seed 5141-5150 的扰动类型/档位（与 t1_r3f2 rand corrector 逐条一致）
RAND_TIER = {
    5141: ("act", 0.9), 5142: ("wind", 1.5), 5143: ("payload", 150.0),
    5144: ("act", 0.85), 5145: ("wind", 1.0), 5146: ("payload", 100.0),
    5147: ("act", 0.9), 5148: ("wind", 0.5), 5149: ("payload", 150.0),
    5150: ("act", 0.85),
}


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def wilson(k, n, z=1.96):
    if n == 0:
        return None
    p = k / n
    den = 1 + z * z / n
    centre = (p + z * z / (2 * n)) / den
    half = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / den
    return [max(0.0, centre - half), min(1.0, centre + half)]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--arm", required=True, choices=["phasegate", "pexpert"])
    ap.add_argument("--gate", default="spec", choices=["spec", "recover-expert"])
    ap.add_argument("--tasks", default="t1,t2,t4,t6,t7,t8")
    ap.add_argument("--limit", type=int, default=0, help="每任务只跑前 N 个 seed（烟测）")
    ap.add_argument("--resume", action="store_true")
    a = ap.parse_args()
    tag = "%s_%s" % (a.arm, a.gate)
    out_root = OUT / tag
    out_root.mkdir(parents=True, exist_ok=True)

    def progress(record):
        line = json.dumps(record, ensure_ascii=False)
        print(line, flush=True)
        with (out_root / "progress.jsonl").open("a", encoding="utf-8") as fh:
            fh.write(line + "\n")
    done = []
    for task_id in [t.strip() for t in a.tasks.split(",") if t.strip()]:
        cfg = TASKS[task_id]
        model = SUITE / cfg["model"]
        assert model.exists(), "model missing: " + str(model)
        seeds = cfg["seeds"][:a.limit] if a.limit else cfg["seeds"]
        for seed in seeds:
            folder = out_root / task_id / ("seed_%d" % seed)
            if (folder / "summary.json").exists():
                if a.resume:
                    progress(dict(task=task_id, seed=seed, skipped=True))
                    done.append((task_id, seed))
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
                   "--headless", "--w7-2p4c-task", cfg["task"],
                   "--w7-2p4c-arm", a.arm,
                   "--w7-2p4c-gate", a.gate,
                   "--w7-2p4c-seed", str(seed),
                   "--w7-2p4c-output", str(folder),
                   "--w7-2p4c-model", str(model),
                   "--follower-asset",
                   "assets/mounted_arl_so101_down_yaw_m90_candidate.usda",
                   "--hold", "0"]
            cmd += cfg["extra"]
            if cfg["task"] == "place":
                cmd += ["--grasp-seed", str(seed)]
            if cfg.get("rand"):
                dist, level = RAND_TIER[seed]
                cmd += ["--w7-2p4c-dist", dist, "--w7-2p4c-level", str(level)]
            if cfg.get("level") is not None:
                cmd += ["--w7-2p4c-level", str(cfg["level"])]
            ok = False
            code = None
            for attempt in range(1, 3):
                if attempt > 1:
                    stamp = time.strftime("%Y%m%d_%H%M%S")
                    target = folder.with_name(
                        folder.name + "__attempt%d_%s" % (attempt - 1, stamp))
                    try:
                        folder.rename(target)
                    except OSError:
                        folder = folder.with_name(
                            folder.name + "__run%d_%s" % (attempt, stamp))
                    folder.mkdir(parents=True, exist_ok=True)
                    time.sleep(3.0)
                (folder / "command.json").write_text(json.dumps(cmd, indent=2),
                                                     encoding="utf-8")
                with (folder / "console.log").open("w", encoding="utf-8") as log:
                    try:
                        r = subprocess.run(cmd, cwd=ROOT, stdout=log,
                                           stderr=subprocess.STDOUT, timeout=900)
                        code = r.returncode
                    except subprocess.TimeoutExpired:
                        code = -9
                ok = code == 0 and (folder / "summary.json").exists()
                progress(dict(task=task_id, seed=seed, attempt=attempt,
                              exit=code, complete=ok))
                if ok:
                    break
            if not ok:
                raise RuntimeError("%s seed %d failed after 2 attempt(s)"
                                   % (task_id, seed))
            done.append((task_id, seed))

    result = dict(task="phase-gated arm: phase division validation",
                  created="2026-11-07", arm=a.arm, gate=a.gate,
                  protocol="results/w7_2p4c_suite/ab_phasegate/protocol.md",
                  per_task={},
                  assets=dict(tasks_module_sha256=sha256_file(
                                  ROOT / "w7_2p4c_tasks.py"),
                              teleop_sha256=sha256_file(ROOT / "teleop_m1.py"),
                              protocol_sha256=sha256_file(
                                  OUT / "protocol.md")))
    for task_id in [t.strip() for t in a.tasks.split(",") if t.strip()]:
        cfg = TASKS[task_id]
        seeds = cfg["seeds"][:a.limit] if a.limit else cfg["seeds"]
        k = 0
        n = 0
        rms = []
        rows = {}
        for seed in seeds:
            p = out_root / task_id / ("seed_%d" % seed) / "summary.json"
            if not p.exists():
                continue
            s = json.loads(p.read_text(encoding="utf-8"))
            rms_key = ("arm_rms_rad" if cfg["task"] == "hover"
                       else "transport_rms_rad" if cfg["task"] == "place"
                       else "joint_rms_post_rad")
            value = s.get(rms_key)
            rows[str(seed)] = dict(pass_=s.get("pass_"), rms=value)
            k += int(bool(s.get("pass_")))
            n += 1
            if value is not None:
                rms.append(float(value))
        result["per_task"][task_id] = dict(
            n=n, k_pass=k, success="%d/%d" % (k, n),
            success_rate=(k / n) if n else None,
            wilson95=wilson(k, n),
            mean_rms=(sum(rms) / len(rms)) if rms else None,
            per_seed=rows)
    out_json = OUT / ("result_%s.json" % tag)
    out_json.write_text(json.dumps(result, ensure_ascii=False, indent=2),
                        encoding="utf-8")
    print(json.dumps({t: dict(success=v["success"], wilson95=v["wilson95"])
                      for t, v in result["per_task"].items()}, ensure_ascii=False),
          flush=True)
    print("### DONE", flush=True)


if __name__ == "__main__":
    main()
