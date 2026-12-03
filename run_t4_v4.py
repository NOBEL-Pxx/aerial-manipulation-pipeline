# -*- coding: utf-8 -*-
"""run_t4_v4.py -- ④ 放置 · 四版（下降横向环每帧 + 释放前稳定闸）runner

protocol：results/w7_2p4c_0deg_place_v4/protocol.md（Chief 2026-11-08 批）
先跑 5121（v3c 失败型）与 5123（v3c 通过型）各一个，看落座偏置能否从 8.4 mm 压到 4 mm 内。
输出：results/w7_2p4c_0deg_place_v4/seed_<S>/（新目录，拒绝覆盖）
"""
import argparse
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "results" / "w7_2p4c_0deg_place_v4"
ASSET = "assets/mounted_arl_so101_down_axis_x_candidate.usda"
MODEL = ROOT / "results" / "w7_2p4b_60hz_0deg_retrain" / "models_rfull_r3.npz"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", default="5121,5123")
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
               "--w7-2p4c-place-v4"]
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
            failures.append(dict(seed=seed, exit=r.returncode, complete=ok))
            continue
        s = json.loads((folder / "summary.json").read_text(encoding="utf-8"))
        print(json.dumps(dict(seed=seed, pass_=s.get("pass_"),
                              align_converged=s.get("align_converged"),
                              align_frames=s.get("align_frames"),
                              release_gate_ok=s.get("release_gate_ok"),
                              release_settle_frames=s.get("release_settle_frames"),
                              release_e_mm=s.get("release_e_mm"),
                              release_de_mm=s.get("release_de_mm"),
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
