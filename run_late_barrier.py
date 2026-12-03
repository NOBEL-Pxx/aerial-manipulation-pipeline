"""One inspection run with the barrier solid but unrendered.

argv[1] tag; argv[2] "unseen" or a metres value for the late-arm path.
"""
import os
import shutil
import subprocess
import sys

BASE = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划"
PY = r"D:\Software\Miniconda3\envs\vla\python.exe"
OUT = os.path.join(BASE, "sweep_out")
CAMPUS = "C:/Users/Administrator/Doubao/chats/2026-10-30/new-chat/campus/lzu_yuzhong_v3.usd"
ASSET = "assets/mounted_arl_so101_down_yaw_m90_candidate.usda"

TAG = sys.argv[1] if len(sys.argv) > 1 else "late_unseen"
MODE = sys.argv[2] if len(sys.argv) > 2 else "unseen"
FREE = len(sys.argv) > 3 and sys.argv[3] == "free"

ENVS = {"WM_STATIC": "0", "WM_BARRIER": "1", "WM_GOAL_K": "0",
        "WM_DEBUG_SENSE": "1"}
if len(sys.argv) > 4:
    ENVS["WM_Z_TOL"] = sys.argv[4]
if MODE == "unseen":
    ENVS["WM_BARRIER_UNSEEN"] = "1"
else:
    ENVS["WM_BARRIER_LATE_M"] = MODE
if FREE:
    ENVS["WM_FREE_THROUGH_PRIOR"] = "1"

os.makedirs(OUT, exist_ok=True)
dst = os.path.join(BASE, f"sweep_{TAG}")
env = dict(os.environ)
for k in ("WM_STATIC", "WM_SEED", "WM_JITTER", "WM_BARRIER_SCALE",
          "WM_BARRIER_SIDE", "WM_BARRIER_DIST", "WM_BARRIER", "WM_GOAL_K",
          "WM_BARRIER_YAW", "WM_BARRIER_LATE_M", "WM_BARRIER_UNSEEN",
          "WM_FREE_THROUGH_PRIOR", "WM_DEBUG_SENSE", "WM_Z_TOL"):
    env.pop(k, None)
env.update(ENVS)

cmd = [PY, os.path.join(BASE, "teleop_m1.py"),
       "--inspection", dst, "--playback-rate", "8", "--hold", "300",
       "--follower-asset", ASSET, "--campus-usd", CAMPUS]
print("CMD", " ".join(cmd))
print("ENV", ENVS)

out = open(os.path.join(OUT, f"{TAG}.out.log"), "w", encoding="utf-8")
err = open(os.path.join(OUT, f"{TAG}.err.log"), "w", encoding="utf-8")
try:
    rc = subprocess.call(cmd, cwd=BASE, env=env, stdout=out, stderr=err, timeout=1500)
except subprocess.TimeoutExpired:
    rc = "timeout"
out.close()
err.close()

src = os.path.join(dst, "summary.json")
if os.path.exists(src):
    shutil.copy2(src, os.path.join(OUT, f"{TAG}.json"))
print("RC", rc, "SUMMARY", os.path.exists(src))
