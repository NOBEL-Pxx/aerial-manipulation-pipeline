"""Compare ramp interventions on the two existing +0.145 N first touches."""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np


def read(path):
    return json.loads(path.read_bytes())


def run(root, source):
    pairs = []
    for group in ("approach_1", "approach_2"):
        outputs = {}
        for ramp in (6, 2):
            folder = root/f"{group}_ramp{ramp}"
            summary, challenge = (read(folder/f) for f in ("summary.json", "challenge.json"))
            if (summary["dose_N"], summary["lateral_mm"], summary["ramp_frames"],
                    summary["direction_mode"]) != (.145, 1.1, ramp, "estimated"):
                raise RuntimeError(f"Unexpected intervention: {folder}")
            if not summary["matched"]["valid"] or len(challenge["frames"]) != 30:
                raise RuntimeError(f"Unmatched challenge: {folder}")
            outputs[ramp] = (summary, challenge)
        slow, a = outputs[6]
        fast, b = outputs[2]
        if slow["direction_frame"] != fast["direction_frame"] or slow["correction_sign"] != fast["correction_sign"]:
            raise RuntimeError("Direction estimate changed before intervention")
        for left, right in zip(a["frames"][:slow["direction_frame"]],
                               b["frames"][:fast["direction_frame"]], strict=True):
            for key, values in left["pre"].items():
                if not np.allclose(values, right["pre"][key], atol=1e-7, rtol=0):
                    raise RuntimeError(f"Pre-intervention state changed: {group}/{key}")
            if left["payload_force_world"] != right["payload_force_world"]:
                raise RuntimeError(f"Perturbation changed: {group}")
        previous = read(source/f"{group}_+0.145_estimated/summary.json")
        if (abs(slow["closure_peak_travel_mm"]-previous["closure_peak_travel_mm"]) > .005
                or slow["passed"] != previous["passed"]):
            raise RuntimeError(f"Six-frame result did not reproduce: {group}")
        capture = source/group/"summary.json"
        pairs.append(dict(group=group, capture_sha256=hashlib.sha256(capture.read_bytes()).hexdigest(),
                          six_frames=slow, two_frames=fast,
                          displacement_change_mm=fast["closure_peak_travel_mm"]-slow["closure_peak_travel_mm"]))
    with (root/"scores.json").open("x", encoding="utf-8") as stream:
        json.dump(pairs, stream, indent=2)
    for pair in pairs:
        print(pair["group"])
        for key in ("six_frames", "two_frames"):
            r = pair[key]
            print(key, {name: r.get(name) for name in (
                "direction_frame", "correction_full_command_frame", "closure_peak_travel_mm",
                "first_over_2mm", "challenge_peak_torque_Nm", "passed", "lift_mm", "hold_s", "reason")})


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    for key in ("root", "source"):
        parser.add_argument(key, type=Path)
    args = parser.parse_args()
    run(args.root, args.source)
