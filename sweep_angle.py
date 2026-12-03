"""Sequential sweep over the injected barrier's yaw angle.

Perception stays off in every run, so the trajectory is the planned route and
only the geometry the vehicle meets changes. Each run writes its own directory;
the summary is copied into sweep_out/ for progress checks.
"""
import os
import shutil
import subprocess

BASE = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划"
PY = r"D:\Software\Miniconda3\envs\vla\python.exe"
OUT = os.path.join(BASE, "sweep_out")
CAMPUS = "C:/Users/Administrator/Doubao/chats/2026-10-30/new-chat/campus/lzu_yuzhong_v3.usd"
ASSET = "assets/mounted_arl_so101_down_yaw_m90_candidate.usda"

RUNS = [
    ("a_yaw00", "0", "baseline, faces aligned with the route axes"),
    ("a_yaw15", "15", "15 deg about z"),
    ("a_yaw30", "30", "30 deg about z"),
    ("a_yaw45", "45", "45 deg about z, edge on the flight line"),
    ("a_yaw60", "60", "60 deg about z"),
]


def main():
    os.makedirs(OUT, exist_ok=True)
    log = os.path.join(OUT, "_progress_angle.txt")
    for i, (tag, yaw, note) in enumerate(RUNS):
        dst = os.path.join(BASE, f"sweep_{tag}")
        env = dict(os.environ)
        for k in ("WM_STATIC", "WM_SEED", "WM_JITTER", "WM_BARRIER_SCALE",
                  "WM_BARRIER_SIDE", "WM_BARRIER_DIST", "WM_BARRIER",
                  "WM_BARRIER_YAW", "WM_GOAL_K"):
            env.pop(k, None)
        env["WM_STATIC"] = "1"
        env["WM_BARRIER_YAW"] = yaw
        cmd = [PY, os.path.join(BASE, "teleop_m1.py"),
               "--inspection", dst, "--playback-rate", "8", "--hold", "300",
               "--follower-asset", ASSET, "--campus-usd", CAMPUS]
        with open(log, "a", encoding="utf-8") as f:
            f.write(f"START {i + 1}/{len(RUNS)} {tag} yaw={yaw} {note}\n")
        out = open(os.path.join(OUT, f"{tag}.out.log"), "w", encoding="utf-8")
        err = open(os.path.join(OUT, f"{tag}.err.log"), "w", encoding="utf-8")
        try:
            rc = subprocess.call(cmd, cwd=BASE, env=env, stdout=out, stderr=err,
                                 timeout=1200)
        except subprocess.TimeoutExpired:
            rc = "timeout"
        out.close()
        err.close()
        src = os.path.join(dst, "summary.json")
        if os.path.exists(src):
            shutil.copy2(src, os.path.join(OUT, f"{tag}.json"))
        with open(log, "a", encoding="utf-8") as f:
            f.write(f"DONE  {i + 1}/{len(RUNS)} {tag} rc={rc} "
                    f"summary={os.path.exists(src)}\n")
    with open(log, "a", encoding="utf-8") as f:
        f.write("ALL DONE\n")


main()
