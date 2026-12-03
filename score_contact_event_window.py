"""Measure sustained unload, reacquisition, and impulse over fixed time windows."""

import argparse
import json
from pathlib import Path


THRESHOLD = .01
STREAK = 3
SETTINGS = ("default", "32_8", "64_16")
CONDITIONS = ("loss", "hold")


def onset(conditions, after=0):
    return next((i+1 for i in range(after, len(conditions)-STREAK+1)
                 if all(conditions[i:i+STREAK])), None)


def summarize(episode, horizon):
    dt, trial = episode["dt"], episode["trial"]
    if abs(dt - 1/60) > 1e-12:
        raise ValueError("Unexpected physics step")
    rows = [row for row in trial["rows"] if row["k"] <= horizon]
    if [row["k"] for row in rows] != list(range(1, len(rows)+1)):
        raise ValueError("Missing or misordered frame")
    valid = [row for row in rows if not row["aborted"]]
    low = [row["force_N"][1] <= THRESHOLD for row in valid]
    loss = onset(low)
    recontact = None if loss is None else onset([not flag for flag in low], loss+STREAK-1)
    bilateral = onset([min(row["force_N"]) > THRESHOLD for row in valid])
    fixed = onset([row["force_N"][0] > THRESHOLD for row in valid])
    impulse = {side: 1000*dt*sum(
        point["normal_force_N"] for row in valid for point in
        (episode["support"][str(row["k"])] if side == "support" else row["manifold"][side]))
        for side in ("moving", "fixed", "support")}

    def confirmation(start):
        return None if start is None else start+STREAK-1

    return dict(window_frames=horizon, observed_frames=len(valid), matched=trial["match"]["valid"],
                truncated=len(valid) < horizon, loss_onset_frame=loss, loss_confirm_frame=confirmation(loss),
                loss_onset_ms=None if loss is None else 1000*dt*loss,
                loss_label=("loss" if loss is not None else
                            "no_sustained_loss" if len(valid) == horizon else "censored_before_window"),
                first_recontact_onset_frame=recontact, first_recontact_confirm_frame=confirmation(recontact),
                fixed_onset_frame=fixed, fixed_confirm_frame=confirmation(fixed),
                bilateral_onset_frame=bilateral, bilateral_confirm_frame=confirmation(bilateral),
                moving_low_frames=[row["k"] for row in valid if row["force_N"][1] <= THRESHOLD],
                cumulative_normal_mNs=impulse)


def run(folder):
    summaries = {}
    for setting in SETTINGS:
        rows = {}
        for condition in CONDITIONS:
            path = folder/f"{setting}_{condition}"/"episode.json"
            case = json.loads(path.read_bytes())
            expected = case["iteration_before"] if setting == "default" else (
                [32, 32, 8, 8] if setting == "32_8" else [64, 64, 16, 16])
            if (case["setting"] != setting or case["condition"] != condition
                    or case["iteration_after"] != expected):
                raise ValueError(f"Mismatched setting or condition: {path}")
            rows[condition] = {h: summarize(case, h) for h in (18, 30)}
        summaries[setting] = rows
    stability = {}
    for horizon in (18, 30):
        cases = {}
        for condition in CONDITIONS:
            group = [summaries[setting][condition][horizon] for setting in SETTINGS]
            matched = all(row["matched"] for row in group)
            target = "loss" if condition == "loss" else "no_sustained_loss"
            loss_reproduced = matched and all(row["loss_label"] == target for row in group)
            frames = [row["loss_onset_frame"] for row in group]
            timing = (matched and max(frames)-min(frames) <= 1
                      if all(value is not None for value in frames) else None)
            impulses = {}
            for side in ("moving", "fixed"):
                values = [row["cumulative_normal_mNs"][side] for row in group]
                tol = max(.02, .15*values[0])
                spread = max(values)-min(values)
                impulses[side] = dict(spread_mNs=spread, tolerance_mNs=tol,
                                      stable=all(not row["truncated"] for row in group) and spread <= tol)
            cases[condition] = dict(loss_label_reproduced=loss_reproduced, loss_timing_consistent=timing,
                                    bilateral_confirmation_frames=[r["bilateral_confirm_frame"] for r in group],
                                    recontact_confirmation_frames=[r["first_recontact_confirm_frame"] for r in group],
                                    impulse=impulses)
        stability[horizon] = dict(**cases,
            primary_labels_reproduced=all(row["loss_label_reproduced"] for row in cases.values()))
    return dict(settings_order=SETTINGS, summaries=summaries, stability=stability)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("folder", type=Path)
    args = parser.parse_args()
    result = run(args.folder)
    with (args.folder/"summary.json").open("x", encoding="utf-8") as stream:
        json.dump(result, stream, indent=2)
    for setting, conditions in result["summaries"].items():
        for case, windows in conditions.items():
            for horizon, row in windows.items():
                print(setting, case, horizon, row)
    print(result["stability"])
