"""Freeze balanced randomized loads and run the matched direction-estimation comparison."""

import argparse
import hashlib
import json
from pathlib import Path
import random
import subprocess
import sys


MODES = ("none", "known", "estimated")
APPROACHES = {
    "approach_1": (.0067, .062, .00344, -.00036),
    "approach_2": (.0072, .059, .00351, .00036),
}


def execute(root):
    rng = random.Random(13507)
    plan = []
    for group in APPROACHES:
        loads = [-.139, -.145, .139, .145]
        rng.shuffle(loads)
        for dose in loads:
            modes = list(MODES)
            rng.shuffle(modes)
            plan.append(dict(group=group, dose_N=dose, modes=modes))
    root.mkdir(parents=True, exist_ok=False)
    lock = dict(seed=13507, approaches=APPROACHES, plan=plan,
                displacement_limit_mm=2., hold_s=3., correction_mm=1.1,
                hashes={str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in map(Path, (
                    __file__, "run_recontact_mission.py", "verify_second_finger_v18.py",
                    "compare_first_touch_bases.py"))})
    (root/"protocol.json").write_text(json.dumps(lock, indent=2), encoding="utf-8")

    def invoke(script, log, *args):
        with log.open("x", encoding="utf-8") as stream:
            subprocess.run([sys.executable, "-u", "-X", "utf8", script, *map(str, args)],
                           stdout=stream, stderr=subprocess.STDOUT, check=True)

    for group, (speed, stand, gap, z) in APPROACHES.items():
        invoke("verify_second_finger_v18.py", root/f"{group}.log", "--centered", "--capture-first-touch",
               "--out", root/group, "--approach-speed", speed, "--standoff-m", stand, "--entry-gap-max", gap,
               f"--vertical-aim={z}")
        print("Captured", group, flush=True)
    for entry in plan:
        group, dose = entry["group"], entry["dose_N"]
        for mode in entry["modes"]:
            name = f"{group}_{dose:+.3f}_{mode}"
            invoke("run_recontact_mission.py", root/f"{name}.log", root/group, root/name, f"--dose={dose}",
                   "--lateral-mm", 0 if mode == "none" else 1.1,
                   "--direction-mode", "legacy" if mode == "none" else mode)
            summary = json.loads((root/name/"summary.json").read_bytes())
            print(name, summary.get("closure_peak_travel_mm"), summary["passed"], flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("root", type=Path)
    execute(parser.parse_args().root)
