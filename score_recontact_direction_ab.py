"""Verify the frozen protocol and summarize matched full-mission outcomes."""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np


def read(path):
    return json.loads(path.read_bytes())


def run(root):
    protocol = read(root/"protocol.json")
    for path, sha in protocol["hashes"].items():
        if hashlib.sha256(Path(path).read_bytes()).hexdigest() != sha:
            raise RuntimeError(f"Frozen input changed: {path}")
    rows = []
    for item in protocol["plan"]:
        group, dose = item["group"], item["dose_N"]
        branches = {}
        same_inputs = None
        for mode in ("none", "known", "estimated"):
            folder = root/f"{group}_{dose:+.3f}_{mode}"
            result, trace = (read(folder/name) for name in ("summary.json", "challenge.json"))
            if result["dose_N"] != dose or len(trace["frames"]) != 30:
                raise RuntimeError(f"Invalid input window: {folder}")
            first = trace["frames"][0]
            initial = np.r_[first["pre"]["root"], first["pre"]["object"],
                            first["pre"]["q"], first["pre"]["qd"], first["payload_force_world"]]
            if same_inputs is None:
                same_inputs = initial
            elif not np.allclose(same_inputs, initial, atol=1e-7, rtol=0):
                raise RuntimeError(f"Branches differ before first intervention: {folder}")
            result["eligible"] = bool(result["matched"]["valid"] and not result["aborted"])
            if not result["eligible"]:
                result["within_2mm"] = None
            else:
                result["within_2mm"] = result["closure_peak_travel_mm"] < 2
            if mode == "estimated":
                result["correct_direction"] = bool(result["correction_sign"] == -np.sign(dose))
                active = [r for r in trace["direction_trace"] if r["correction_sign"] is not None]
                if active and active[0]["frame"] != result["direction_frame"]:
                    raise RuntimeError(f"Direction latch log differs: {folder}")
            branches[mode] = result
        rows.append(dict(group=group, dose_N=dose, branches=branches))
    stats = {}
    for label, select in (("all", lambda _: True), ("negative", lambda d: d < 0),
                          ("positive", lambda d: d > 0)):
        batch = [r for r in rows if select(r["dose_N"])]
        stats[label] = {}
        for mode in ("none", "known", "estimated"):
            entries = [r["branches"][mode] for r in batch]
            stats[label][mode] = dict(total=len(entries), eligible=sum(r["eligible"] for r in entries),
                within_2mm=sum(r["within_2mm"] is True for r in entries),
                lifted_and_held=sum(r["passed"] and r["hold_s"] >= 3. for r in entries))
    result = dict(protocol=protocol, stats=stats, pairs=rows)
    serialized = json.dumps(result, indent=2)
    with (root/"scores.json").open("x", encoding="utf-8") as stream:
        stream.write(serialized)
    for r in rows:
        print(r["group"], r["dose_N"], {key: (v.get("closure_peak_travel_mm"),
              v.get("lift_mm"), v["passed"], v["direction_frame"], v["correction_sign"], v.get("reason"))
              for key, v in r["branches"].items()})
    print(json.dumps(stats, indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("root", type=Path)
    run(parser.parse_args().root)
