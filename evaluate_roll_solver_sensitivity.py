"""Compare matched low-dose pulses across fixed PhysX iteration counts."""

import argparse
import json
from pathlib import Path

from evaluate_roll_amplitudes import GAP, FORCE, load, record, symmetric
from evaluate_first_touch_pulses import readout


def compare(folder, original):
    previous = load(original/"scores.json")
    groups = {"default": dict(decomposition=previous["pairs"]["quarter"]["decomposition"],
                              pulses=[previous["measured"][key]
                                      for key in ("quarter_pos", "quarter_neg")])}
    for name, expected in (("mid", [32, 32, 8, 8]), ("high", [64, 64, 16, 16])):
        null_path = folder/f"{name}_null_a"/"pulse.json"
        if not null_path.exists():
            null_path = folder/f"{name}_null_a_retry"/"pulse.json"
        calibration = load(null_path)
        if calibration["solver_min_max_position_velocity"] != expected:
            raise ValueError(f"Incorrect solver settings in {name}")
        baseline_readout = readout(calibration)
        readings = []
        for case, amplitude in (("null_a", 0.), ("roll_pos", .005), ("roll_neg", -.005)):
            path = null_path if case == "null_a" else folder/f"{name}_{case}"/"pulse.json"
            episode = load(path)
            if episode["solver_min_max_position_velocity"] != expected:
                raise ValueError(f"Incorrect solver settings in {path}")
            row = episode["readings"][1]
            measured = readout(episode)
            result = dict(case=case, match=episode["trial"]["match"],
                          unfiltered_null_contrast={
                              metric: measured[metric]-baseline_readout[metric]
                              for metric in (GAP, FORCE)
                          },
                          first_step_normal_force_N=row["force_N"],
                          first_step_point_force_N=row["first_point_force_N"],
                          first_touch_point_force_N=episode["readings"][0]["first_point_force_N"],
                          loaded_support_points=[
                              sum(c["normal_force_N"] > 0 for c in step["support_contacts"])
                              for step in episode["readings"][:2]
                          ])
            try:
                result["contrast"] = record(path, amplitude, calibration)
            except ValueError as exc:
                result["excluded"] = str(exc)
            readings.append(result)
        pulses = [r["contrast"] for r in readings[1:] if "contrast" in r]
        valid = all("contrast" in r for r in readings)
        groups[name] = dict(settings=expected, matched=valid, observations=readings, pulses=pulses,
                            decomposition=symmetric(pulses) if valid else None)
    mid, high = (groups[key] for key in ("mid", "high"))
    if mid["matched"] and high["matched"]:
        agreement = [a[GAP]*b[GAP] > 0 and abs(a[GAP]-b[GAP]) < .05
                     for a, b in zip(mid["pulses"], high["pulses"], strict=True)]
    else:
        agreement = None
    return dict(groups=groups, high_count_sign_agreement=agreement)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("folder", type=Path)
    parser.add_argument("original", type=Path)
    args = parser.parse_args()
    result = compare(args.folder, args.original)
    with (args.folder/"summary.json").open("x", encoding="utf-8") as stream:
        json.dump(result, stream, indent=2)
    for key, group in result["groups"].items():
        print(key, group.get("matched"), [(r[GAP], r[FORCE]) for r in group["pulses"]],
              group["decomposition"])
        for row in group.get("observations", []):
            print(row["case"], row["first_step_point_force_N"], row["unfiltered_null_contrast"],
                  row.get("excluded", ""))
    print("same sign and within tolerance", result["high_count_sign_agreement"])
