# -*- coding: utf-8 -*-
"""run_t5_v7.py -- ⑤ 推 · v7（接触点下移 12 mm + 楔入闸下移）runner

protocol：results/w7_2p4c_0deg/t5_v7/protocol.md（Chief 2026-11-08 批）
判据与 90° 逐字同；先单 seed 5131。**不传 --follower-asset**，用于同时验证新默认资产=0°。
输出：results/w7_2p4c_0deg/t5_v7/seed_<S>/（新目录，拒绝覆盖）
"""
import argparse
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "results" / "w7_2p4c_0deg" / "t5_v7"
ASSET = "assets/mounted_arl_so101_down_axis_x_candidate.usda"
MODEL = ROOT / "results" / "w7_2p4b_60hz_0deg_retrain" / "models_rfull_r3.npz"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", default="5131")
    ap.add_argument("--out-dir", default=str(OUT))
    ap.add_argument("--dry-run", action="store_true")
    a = ap.parse_args()
    out_root = Path(a.out_dir)
    seeds = [int(s) for s in a.seeds.split(",") if s.strip()]
    failures = []
    for seed in seeds:
        folder = out_root / ("seed_%d" % seed)
        cmd = [sys.executable, "-u", "-X", "utf8", "teleop_m1.py", "--headless",
               "--t5-v7", "--t5-v7-output", str(folder),
               "--w7-2p4c-push", "--physical-grasp", "--hover-controller", "v3",
               "--w7-2p4c-seed", str(seed),
               "--grasp-seed", str(seed), "--grasp-jitter", ".003",
               "--grasp-close", "0.85", "--grip-center-depth", "0.08",
               # v7 单 seed 故意不传 --follower-asset：同时 smoke 验证新默认资产 = 0°（axis_x）
               "--w7-2p4c-model", str(MODEL), "--hold", "0"]
        if a.dry_run:
            print(json.dumps(dict(seed=seed, cmd=cmd), ensure_ascii=False), flush=True)
            continue
        folder.mkdir(parents=True, exist_ok=True)
        if (folder / "summary.json").exists():
            raise RuntimeError("Refusing overwrite: " + str(folder))
        (folder / "command.json").write_text(json.dumps(cmd, indent=2), encoding="utf-8")
        with (folder / "console.log").open("w", encoding="utf-8") as log:
            r = subprocess.run(cmd, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT,
                               timeout=2400)
        ok = (folder / "summary.json").exists()
        print(json.dumps(dict(seed=seed, exit=r.returncode, complete=ok),
                         ensure_ascii=False), flush=True)
        if r.returncode != 0 or not ok:
            failures.append(dict(seed=seed, exit=r.returncode, complete=ok))
            continue
        s = json.loads((folder / "summary.json").read_text(encoding="utf-8"))
        print(json.dumps(dict(seed=seed, pass_=s.get("pass_"),
                              contact_peak_N=s.get("contact_force_peak_N"),
                              final_obj_pos=s.get("final_obj_pos"),
                              verify_ok_frames=s.get("verify_ok_frames"),
                              lift_drag_mm=s.get("lift_drag_mm"),
                              force_stats=s.get("force_stats"),
                              dz_saturated_frac=s.get("dz_saturated_frac"),
                              wedge_stats=s.get("wedge_stats"),
                              ceiling_stats=s.get("ceiling_stats"),
                              dz_stats=s.get("dz_stats"),
                              abort=s.get("abort")), ensure_ascii=False), flush=True)
    print(json.dumps(dict(failures=failures), ensure_ascii=False), flush=True)
    print("### DONE", flush=True)


if __name__ == "__main__":
    main()
