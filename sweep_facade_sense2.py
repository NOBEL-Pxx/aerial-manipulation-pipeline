"""Facades 4-7 with perception ON and one barrier each.

Extends sweep_facade_sense.py. The first four facades supplied 28 gate decisions
spanning coverage 0.32-0.56; these four add facades the planner reaches by a
different corridor, which is where higher coverage becomes possible. Same
barrier expression and same sensing settings so the points are poolable.
"""
import json, os, shutil, subprocess

BASE = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划"
PY = r"D:\Software\Miniconda3\envs\vla\python.exe"
OUT = os.path.join(BASE, "sweep_out")
CAMPUS = "C:/Users/Administrator/Doubao/chats/2026-10-30/new-chat/campus/lzu_yuzhong_v3.usd"
ASSET = "assets/mounted_arl_so101_down_yaw_m90_candidate.usda"

RUNS = [
    ("s_k4", {"WM_BARRIER": "1", "WM_GOAL_K": "4"}, "facade 4, barrier 28 m, sensing"),
    ("s_k5", {"WM_BARRIER": "1", "WM_GOAL_K": "5"}, "facade 5, barrier 28 m, sensing"),
    ("s_k6", {"WM_BARRIER": "1", "WM_GOAL_K": "6"}, "facade 6, barrier 28 m, sensing"),
    ("s_k7", {"WM_BARRIER": "1", "WM_GOAL_K": "7"}, "facade 7, barrier 28 m, sensing"),
]

def main():
    os.makedirs(OUT, exist_ok=True)
    log = os.path.join(OUT, "_progress_facade_sense2.txt")
    for i, (tag, envs, note) in enumerate(RUNS):
        dst = os.path.join(BASE, f"sweep_{tag}")
        env = dict(os.environ)
        for k in ("WM_STATIC", "WM_SEED", "WM_JITTER", "WM_BARRIER_SCALE",
                  "WM_BARRIER_SIDE", "WM_BARRIER_DIST", "WM_BARRIER", "WM_GOAL_K"):
            env.pop(k, None)
        env["WM_STATIC"] = "0"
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
                                 timeout=1500)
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
