"""Compare normal, friction, and friction plus drive with the unchanged gate."""

import argparse
import json
from pathlib import Path

import numpy as np

from contact_friction_drive import build, predict
from evaluate_contact_impulse_step import evaluate, score_predictions


def run(folder, archived):
    cases = {}
    for name in ("null_a", "null_b", "roll_pos", "roll_neg", "lateral_pos", "lateral_neg"):
        replay = json.loads((folder/name/"pulse.json").read_bytes())
        original = json.loads((archived/name/"pulse.json").read_bytes())
        for r, o in zip(replay["readings"], original["readings"], strict=True):
            if r["force_N"] != o["force_N"] or r["probes"] != o["probes"]:
                raise ValueError(f"Measurement changed the replay trajectory in {name}")
        cases[name] = replay
    null = cases["null_a"]
    result = {"normal": evaluate(null, folder)}
    for name, enable in (("friction", False), ("friction_drive", True)):
        model = build(null, enable)
        result[name] = score_predictions(null, folder, lambda dose: predict(model, dose))
        result[name]["moving_calibrated_traction_ratio"] = float(model["slip_ratios"].sum())
    measured = {}
    baseline = null["readings"][1]
    for name, case in cases.items():
        row = case["readings"][1]
        impulses = {}
        for part, patches in row["friction"].items():
            impulse = np.array([p["impulse_Ns"] for p in patches]).reshape(-1, 3)
            impulses[part] = dict(net_mNs=(1000*impulse.sum(axis=0)).tolist(),
                                  sum_norms_mNs=float(1000*np.linalg.norm(impulse, axis=1).sum()))
        measured[name] = dict(impulses=impulses, gripper=row["drive"],
            velocity_delta_rad_s=row["drive"]["velocity_rad_s"]-baseline["drive"]["velocity_rad_s"],
            projected_force_delta_mNm=1000*(row["drive"]["projected_joint_force_Nm"]-
                                            baseline["drive"]["projected_joint_force_Nm"]),
            post_pd_delta_mNm=1000*(row["drive"]["pd_from_post_state_Nm"]-
                                     baseline["drive"]["pd_from_post_state_Nm"]))
    result["measured"] = measured
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("folder", type=Path)
    parser.add_argument("archived", type=Path)
    args = parser.parse_args()
    report = run(args.folder, args.archived)
    with (args.folder/"comparison.json").open("x", encoding="utf-8") as stream:
        json.dump(report, stream, indent=2)
    for model, outcome in report.items():
        if model == "measured":
            continue
        print(model, "PASS" if outcome["pass_gate"] else "FAIL")
        for channel, group in outcome["channels"].items():
            for metric, comparison in group["comparison"].items():
                print(channel, metric, comparison)
