# -*- coding: utf-8 -*-
"""run_t4_v3.py -- ④ 放置 · 三版控制律修订 1（P + 梯形限速 + 速度门控冻结）runner

protocol：results/w7_2p4c_0deg_place_v3b/protocol.md（`96F1D19C…`，预注册）
代码：w7_2p4c_place_v3.py 修订后（任一帧超差**立即解冻**，逐字对齐 PR-4.2）
判据与 90° 逐字同；单 seed pilot 用 `place_v3b/`，10 seed 批量用 `place_v3c/`。
输出：<out-dir>/seed_<S>/（新目录，拒绝覆盖）
"""
import argparse
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "results" / "w7_2p4c_0deg_place_v3c"
ASSET = "assets/mounted_arl_so101_down_axis_x_candidate.usda"
MODEL = ROOT / "results" / "w7_2p4b_60hz_0deg_retrain" / "models_rfull_r3.npz"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", default="5121")
    ap.add_argument("--out-dir", default=str(OUT))
    ap.add_argument("--dry-run", action="store_true")
    a = ap.parse_args()
    out_root = Path(a.out_dir)
    seeds = [int(s) for s in a.seeds.split(",") if s.strip()]
    failures = []
    for seed in seeds:
        folder = out_root / ("seed_%d" % seed)
        cmd = [sys.executable, "-u", "-X", "utf8", "teleop_m1.py", "--headless",
               "--w7-2p4c-task", "place", "--w7-2p4c-place",
               "--physical-grasp", "--grip-adaptive", "--hover-controller", "v3",
               "--grasp-close", "0.85", "--grip-center-depth", "0.08",
               "--follower-asset", ASSET,
               "--w7-2p4c-seed", str(seed),
               "--grasp-seed", str(seed), "--grasp-jitter", ".003",
               "--w7-2p4c-output", str(folder),
               "--w7-2p4c-model", str(MODEL), "--hold", "0",
               "--w7-2p4c-place-v3"]
        if a.dry_run:
            print(json.dumps(dict(seed=seed, cmd=cmd), ensure_ascii=False), flush=True)
            continue
        folder.mkdir(parents=True, exist_ok=True)
        if (folder / "summary.json").exists():
            raise RuntimeError("Refusing overwrite: " + str(folder))
        (folder / "command.json").write_text(json.dumps(cmd, indent=2), encoding="utf-8")
        with (folder / "console.log").open("w", encoding="utf-8") as log:
            r = subprocess.run(cmd, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT,
                               timeout=3600)
        ok = (folder / "summary.json").exists()
        print(json.dumps(dict(seed=seed, exit=r.returncode, complete=ok),
                         ensure_ascii=False), flush=True)
        if r.returncode != 0 or not ok:
            # 10 seed 批量：单 seed 崩溃不中断整批；失败如实记入 failures，最后统一打印
            failures.append(dict(seed=seed, exit=r.returncode, complete=ok))
            continue
        s = json.loads((folder / "summary.json").read_text(encoding="utf-8"))
        print(json.dumps(dict(seed=seed, pass_=s.get("pass_"),
                              transport_rms=s.get("transport_rms_rad"),
                              align_converged=s.get("align_converged"),
                              align_frames=s.get("align_frames"),
                              align_min_err_mm=s.get("align_min_err_mm"),
                              freeze_attempts=s.get("align_freeze_attempts"),
                              align_freeze_ok=s.get("align_freeze_ok"),
                              x_sign_flips=s.get("align_x_sign_flips"),
                              descend_frames=s.get("descend_frames_used"),
                              landed=s.get("landed_on_post2"),
                              verify_ok_frames=s.get("verify_ok_frames"),
                              final_obj_pos=s.get("final_obj_pos"),
                              slip_flag=s.get("slip_flag"),
                              abort=s.get("abort")), ensure_ascii=False), flush=True)
    print(json.dumps(dict(failures=failures), ensure_ascii=False), flush=True)
    print("### DONE", flush=True)


if __name__ == "__main__":
    main()
