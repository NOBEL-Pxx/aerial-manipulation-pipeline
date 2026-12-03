# -*- coding: utf-8 -*-
"""run_t5_v3_tip.py -- ⑤ 推 · 方案 3（闭合指尖**端面**接触，替换内表面锚点）runner

protocol：results/w7_2p4c_0deg/t5_v2/protocol.md（方案 1 无效 → 启用方案 3）
判据与两条硬约束不动；先单 seed 5131，通过再报 Chief 批批量。
输出：results/w7_2p4c_0deg/t5_v3_tip/seed_<S>/（新目录，拒绝覆盖）
"""
import argparse
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "results" / "w7_2p4c_0deg" / "t5_v3_tip"
ASSET = "assets/mounted_arl_so101_down_axis_x_candidate.usda"
MODEL = ROOT / "results" / "w7_2p4b_60hz_0deg_retrain" / "models_rfull_r3.npz"
SEEDS = [5131]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", default="5131")
    ap.add_argument("--out-dir", default=str(OUT))
    ap.add_argument("--dry-run", action="store_true")
    a = ap.parse_args()
    out_root = Path(a.out_dir)
    seeds = [int(s) for s in a.seeds.split(",") if s.strip()]
    for seed in seeds:
        folder = out_root / ("seed_%d" % seed)
        cmd = [sys.executable, "-u", "-X", "utf8", "teleop_m1.py", "--headless",
               "--t5-v2", "--t5-v2-output", str(folder),
               "--t5-tip-anchor",
               "--w7-2p4c-push", "--physical-grasp", "--hover-controller", "v3",
               "--w7-2p4c-seed", str(seed),
               "--grasp-seed", str(seed), "--grasp-jitter", ".003",
               "--grasp-close", "0.85", "--grip-center-depth", "0.08",
               "--follower-asset", ASSET,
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
        print(json.dumps(dict(seed=seed, exit=r.returncode, complete=ok)), flush=True)
        if r.returncode != 0 or not ok:
            raise RuntimeError("seed %d failed" % seed)
        s = json.loads((folder / "summary.json").read_text(encoding="utf-8"))
        print(json.dumps(dict(seed=seed, anchor_mode=s.get("anchor_mode"),
                              anchor_local_m=s.get("anchor_local_m"),
                              tip_z_m=s.get("tip_z_m"),
                              pass_=s.get("pass_"),
                              contact_peak_N=s.get("contact_force_peak_N"),
                              final_obj_pos=s.get("final_obj_pos"),
                              verify_ok_frames=s.get("verify_ok_frames"),
                              lift_drag_mm=s.get("lift_drag_mm"),
                              repress_count=s.get("repress_count"),
                              abort=s.get("abort")), ensure_ascii=False), flush=True)
    print("### DONE", flush=True)


if __name__ == "__main__":
    main()
