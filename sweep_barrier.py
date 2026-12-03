"""Sequential sweep: barrier placement/offset, then false-alarm trials.

Every run writes to its own directory; the summary is copied into sweep_out/
so progress can be checked without opening each run folder.
"""
import json, os, shutil, subprocess, sys

BASE = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划"
PY = r"D:\Software\Miniconda3\envs\vla\python.exe"
OUT = os.path.join(BASE, "sweep_out")
CAMPUS = "C:/Users/Administrator/Doubao/chats/2026-10-30/new-chat/campus/lzu_yuzhong_v3.usd"
ASSET = "assets/mounted_arl_so101_down_yaw_m90_candidate.usda"

# (tag, env overrides, note)
RUNS = [
    ("b_dist16",  {"WM_BARRIER_DIST": "16"}, "barrier 16 m along route"),
    ("b_dist20",  {"WM_BARRIER_DIST": "20"}, "barrier 20 m along route"),
    ("b_dist24",  {"WM_BARRIER_DIST": "24"}, "barrier 24 m along route"),
    ("b_dist34",  {"WM_BARRIER_DIST": "34"}, "barrier 34 m along route"),
    ("b_side_m2", {"WM_BARRIER_SIDE": "-2.0"}, "lateral -2.0 m"),
    ("b_side_p2", {"WM_BARRIER_SIDE": "2.0"}, "lateral +2.0 m"),
    ("b_side_p4", {"WM_BARRIER_SIDE": "4.0"}, "lateral +4.0 m"),
    ("fa_k0", {"WM_BARRIER": "0", "WM_GOAL_K": "0"}, "no barrier, facade 0"),
    ("fa_k1", {"WM_BARRIER": "0", "WM_GOAL_K": "1"}, "no barrier, facade 1"),
    ("fa_k2", {"WM_BARRIER": "0", "WM_GOAL_K": "2"}, "no barrier, facade 2"),
    ("fa_k3", {"WM_BARRIER": "0", "WM_GOAL_K": "3"}, "no barrier, facade 3"),
]

def main():
    os.makedirs(OUT, exist_ok=True)
    log = os.path.join(OUT, "_progress.txt")
    for i, (tag, envs, note) in enumerate(RUNS):
        dst = os.path.join(BASE, f"sweep_{tag}")
        env = dict(os.environ)
        for k in ("WM_STATIC", "WM_SEED", "WM_JITTER", "WM_BARRIER_SCALE",
                  "WM_BARRIER_SIDE", "WM_BARRIER_DIST", "WM_BARRIER", "WM_GOAL_K"):
            env.pop(k, None)
        env["WM_STATIC"] = "1" if tag.startswith("b_") else "0"
        env.update(envs)
        cmd = [PY, os.path.join(BASE, "teleop_m1.py"),
               "--inspection", dst, "--playback-rate", "8", "--hold", "300",
               "--follower-asset", ASSET, "--campus-usd", CAMPUS]
        with open(log, "a", encoding="utf-8") as f:
            f.write(f"START {i+1}/{len(RUNS)} {tag} {note} env={envs}\n")
        out = open(os.path.join(OUT, f"{tag}.out.log"), "w", encoding="utf-8")
        err = open(os.path.join(OUT, f"{tag}.err.log"), "w", encoding="utf-8")
        try:
            rc = subprocess.call(cmd, cwd=BASE, env=env, stdout=out, stderr=err,
                                 timeout=1200)
        except subprocess.TimeoutExpired:
            rc = "timeout"
        out.close(); err.close()
        src = os.path.join(dst, "summary.json")
        if os.path.exists(src):
            shutil.copy2(src, os.path.join(OUT, f"{tag}.json"))
        with open(log, "a", encoding="utf-8") as f:
            f.write(f"DONE  {i+1}/{len(RUNS)} {tag} rc={rc} summary={os.path.exists(src)}\n")
    with open(log, "a", encoding="utf-8") as f:
        f.write("ALL DONE\n")

main()
