"""Score 8-step normal impulses and sustained unloading across PhysX settings."""

import argparse
import json
from pathlib import Path

from evaluate_first_touch_pulses import readout


HORIZON = 8
SIDES = ("moving", "fixed", "support")
DOSES = {"null": 0., "positive": .005, "negative": -.005}


def read(path):
    return json.loads(path.read_bytes())


def window(case, dose):
    if abs(case["amplitude"]-dose) > 1e-12:
        raise ValueError("Unexpected pulse amplitude")
    dt = case["dt"]
    if abs(dt-1/60) > 1e-12:
        raise ValueError("Unexpected physics step")
    observations, steps = case["readings"][1:], case["trial"]["rows"]
    if (len(steps) != HORIZON or len(observations) != HORIZON or case["trial"]["aborted"]
            or [r["k"] for r in steps] != list(range(1, HORIZON+1))
            or [r["frame"] for r in observations] != list(range(1, HORIZON+1))):
        raise ValueError("Short window missing one or more valid steps")
    series = {side: [] for side in SIDES}
    forces = []
    for r, trace in zip(observations, steps, strict=True):
        for side in SIDES:
            points = (r["support_contacts"] if side == "support"
                      else trace["manifold"][side])
            series[side].append(1000*dt*sum(p["normal_force_N"] for p in points))
        forces.append(r["force_N"][1])
    loss = next((k+1 for k in range(HORIZON-2)
                 if max(forces[k:k+3]) <= .01), None)
    return dict(amplitude_Nm=dose, match=case["trial"]["match"],
                cumulative_normal_mNs={key: sum(values) for key, values in series.items()},
                per_step_normal_mNs=series, moving_force_N=forces,
                loss_start_frame=loss, loss_confirm_frame=None if loss is None else loss+2,
                loss_start_ms=None if loss is None else 1000*dt*loss,
                right_censored=loss is None, first_step=readout(case))


def score(restart, iteration, archived, original):
    paths = {
        "default": [original/"null_a", archived/"quarter_pos", archived/"quarter_neg"],
        "default_restart": [restart/"null_a", restart/"roll_pos", restart/"roll_neg"],
        "32_8": [iteration/f"mid_{k}" for k in ("null_a", "roll_pos", "roll_neg")],
        "64_16": [iteration/f"high_{k}" for k in ("null_a_retry", "roll_pos", "roll_neg")],
    }
    groups = {}
    for name, locations in paths.items():
        data = {}
        for (key, dose), location in zip(DOSES.items(), locations, strict=True):
            case = read(location/"pulse.json")
            if name == "default_restart":
                if (not case["solver_backend_restarted"] or
                        case["solver_before_restart"] != case["solver_min_max_position_velocity"]):
                    raise ValueError("Restart control changed iteration bounds")
            row = window(case, dose)
            row["iteration_bounds"] = case.get("solver_min_max_position_velocity")
            data[key] = row
        baseline = data["null"]
        for row in data.values():
            row["null_contrast_normal_mNs"] = {
                side: row["cumulative_normal_mNs"][side]-baseline["cumulative_normal_mNs"][side]
                for side in SIDES}
            key = "second_gap_rate_mm_s"
            row["first_step_gap_null_contrast_mm_s"] = row["first_step"][key]-baseline["first_step"][key]
        groups[name] = data

    stability = {}
    for dose in DOSES:
        rows = [data[dose] for data in groups.values()]
        matched = all(row["match"]["valid"] for row in rows)
        impulse = {}
        for side in SIDES[:2]:
            totals = [row["cumulative_normal_mNs"][side] for row in rows]
            tolerance = max(.02, .15*totals[0])
            spread = max(totals)-min(totals)
            impulse[side] = dict(spread_mNs=spread, tolerance_mNs=tolerance, stable=spread <= tolerance)
        loss = [row["loss_start_frame"] for row in rows]
        if all(k is None for k in loss):
            timing = "all_right_censored"
        elif any(k is None for k in loss):
            timing = "mixed_censoring"
        else:
            timing = "stable" if max(loss)-min(loss) <= 1 else "unstable"
        direction = {}
        if dose != "null":
            for side in SIDES[:2]:
                changes = [row["null_contrast_normal_mNs"][side] for row in rows]
                direction[side] = ("positive" if min(changes) > .02 else
                                   "negative" if max(changes) < -.02 else "not_resolved_consistently")
        stability[dose] = dict(matched=matched, cumulative=impulse, loss_status=timing,
                               loss_start_frames=loss, dose_response_direction=direction,
                               stable_short_window=matched and all(x["stable"] for x in impulse.values())
                               and timing in ("stable", "all_right_censored"))
    stable_labels = all(case["stable_short_window"] for case in stability.values())
    stable_response = all(case["dose_response_direction"].get("moving") in ("positive", "negative")
                          for key, case in stability.items() if key != "null")
    return dict(window_steps=HORIZON, groups=groups, stability=stability,
                gate_for_this_snapshot=stable_labels and stable_response)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    for name in ("restart", "iteration", "archived", "original"):
        parser.add_argument(name, type=Path)
    args = parser.parse_args()
    result = score(args.restart, args.iteration, args.archived, args.original)
    with (args.restart/"summary.json").open("x", encoding="utf-8") as stream:
        json.dump(result, stream, indent=2)
    for setting, group in result["groups"].items():
        print(setting, [(key, row["cumulative_normal_mNs"], row["loss_start_frame"])
                        for key, row in group.items()])
    print(result["stability"])
