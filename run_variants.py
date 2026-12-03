"""One gated inspection run under explicit environment overrides.

Usage: python run_variants.py <tag> KEY=VALUE [KEY=VALUE ...]
Everything not named here is inherited, except the WM_* switches this file
resets so a run cannot silently pick up a leftover value.
"""
import json
import os
import shutil
import subprocess
import sys
import time

BASE = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划"
PY = r"D:\Software\Miniconda3\envs\vla\python.exe"
OUT = os.path.join(BASE, "sweep_out")
CAMPUS = "C:/Users/Administrator/Doubao/chats/2026-10-30/new-chat/campus/lzu_yuzhong_v3.usd"
ASSET = "assets/mounted_arl_so101_down_yaw_m90_candidate.usda"

TAG = sys.argv[1]
OVR = dict(a.split("=", 1) for a in sys.argv[2:])

CLEAR = [k for k in os.environ if k.startswith("WM_")]
env = dict(os.environ)
for k in CLEAR:
    env.pop(k, None)
env.update(OVR)

os.makedirs(OUT, exist_ok=True)
dst = os.path.join(BASE, f"sweep_{TAG}")
cmd = [PY, os.path.join(BASE, "teleop_m1.py"),
       "--inspection", dst, "--playback-rate", "8", "--hold", "300",
       "--follower-asset", ASSET, "--campus-usd", CAMPUS]
t0 = time.time()
with open(os.path.join(OUT, f"{TAG}.cmd.txt"), "w", encoding="utf-8") as f:
    f.write("CMD " + " ".join(cmd) + "\n")
    f.write("ENV " + json.dumps(OVR, sort_keys=True) + "\n")
    f.write("START " + time.strftime("%Y-%m-%d %H:%M:%S") + "\n")

out = open(os.path.join(OUT, f"{TAG}.out.log"), "w", encoding="utf-8")
err = open(os.path.join(OUT, f"{TAG}.err.log"), "w", encoding="utf-8")
try:
    rc = subprocess.call(cmd, cwd=BASE, env=env, stdout=out, stderr=err, timeout=1800)
except subprocess.TimeoutExpired:
    rc = "timeout"
out.close()
err.close()

src = os.path.join(dst, "summary.json")
if os.path.exists(src):
    shutil.copy2(src, os.path.join(OUT, f"{TAG}.json"))
print("TAG", TAG, "RC", rc, "SUMMARY", os.path.exists(src),
      "SECS", round(time.time() - t0, 1))
