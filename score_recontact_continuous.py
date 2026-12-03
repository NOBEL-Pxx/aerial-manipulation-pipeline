"""Score rolling one-step forecasts from first touch without onset labels."""

import argparse
from concurrent.futures import ProcessPoolExecutor
import hashlib
import json
from pathlib import Path

import numpy as np

from audit_recontact_activation import witness
from audit_recontact_tangents import JAW_FRICTION, friction_solver
from predict_recontact_implicit import SETTINGS, contact_geometry, predict, read
from validate_fixed_arrival import event_times


METHODS = ("frozen", "transported")
HORIZON = 30
THRESHOLD_N = .01


def compare(work):
    setting, inputs_path, archive_path = work
    sample, archive = read(inputs_path), read(archive_path)
    truth_rows = archive["trial"]["rows"]
    history = [archive["trial"]["manifold"], *(r["manifold"] for r in truth_rows)]
    solve = friction_solver(JAW_FRICTION, max_iterations=100000)
    frames = []
    for inputs in sample["frames"]:
        k = inputs["frame"]
        current = history[k-1]
        geometry = contact_geometry(current, inputs["pre"], inputs["model"], tangent=True)
        gap = geometry[2]
        previous_gap = gap[0] if k == 1 else witness({"manifold": history[k-2]})["separation_m"]
        transported = max(0., gap[0]+min(0., gap[0]-previous_gap))
        forecasts, unresolved = {}, {}
        for method, moving_gap in (("frozen", gap[0]), ("transported", transported)):
            adjusted = gap.copy()
            adjusted[0] = moving_gap
            try:
                solution = predict(inputs, (*geometry[:2], adjusted, *geometry[3:]),
                                   sample["dt"], True, False, solve)
            except RuntimeError as exc:
                if not str(exc).startswith("2-D Coulomb projected impulse residual"):
                    raise
                forecasts[method] = None
                unresolved[method] = str(exc)
            else:
                forecasts[method] = solution["force_N"]
        frames.append(dict(frame=k, pre_gap_m=gap[0], transported_gap_m=transported,
                           forecasts_N=forecasts, unresolved=unresolved))
    if [r["frame"] for r in frames] != list(range(1, HORIZON+1)):
        raise RuntimeError("Non-contiguous input")
    for output, truth_row in zip(frames, truth_rows, strict=True):
        output["truth_N"] = truth_row["force_N"]
    return dict(group=sample["group"], load_N=sample["dose"], setting=setting, frames=frames)


def capture(trace):
    # A missing prediction cannot confirm a three-frame run.
    return event_times([row if row is not None else [0., 0.] for row in trace])["capture"]


def summarize(rows):
    result = {}
    for method in METHODS:
        stats = dict(tp=0, fp=0, tn=0, fn=0, unknown=0, early_capture=[], exact_capture=0, late_capture=[],
                     early_after_loss=[], first_load_in_failure=0, early_false_load_frames=0,
                     unresolved=0, incomplete_episodes=0)
        for r in rows:
            trace = [f["forecasts_N"][method] for f in r["frames"]]
            actual = r["actual_capture"]
            predicted = capture(trace)
            r.setdefault("predicted_capture", {})[method] = predicted
            missing = sum(v is None for v in trace)
            stats["unresolved"] += missing
            stats["incomplete_episodes"] += bool(missing)
            outcome = ("unknown" if missing and predicted is None else
                       "tp" if actual is not None and predicted is not None else
                       "fn" if actual is not None else "fp" if predicted is not None else "tn")
            stats[outcome] += 1
            if actual is not None and predicted is not None:
                difference = predicted-actual
                if difference < 0:
                    stats["early_capture"].append(difference)
                elif difference > 0:
                    stats["late_capture"].append(difference)
                else:
                    stats["exact_capture"] += 1
            start = r["actual_loss"]
            first = None if start is None else next((i for i in range(start+1, HORIZON+1)
                if trace[i-1] is not None and trace[i-1][1] > THRESHOLD_N), None)
            r.setdefault("predicted_first_moving_load_after_loss", {})[method] = first
            true_first = r["actual_first_moving_load_after_loss"]
            if actual is None and first is not None:
                stats["first_load_in_failure"] += 1
            if first is not None and true_first is not None and first < true_first:
                stats["early_after_loss"].append(first-true_first)
            stop = true_first or HORIZON+1
            if start is not None:
                stats["early_false_load_frames"] += sum(
                    trace[i-1] is not None and trace[i-1][1] > THRESHOLD_N for i in range(start+1, stop))
        result[method] = stats
    return result


def run(folder, source, workers):
    from validate_contact_transitions import force_clocks

    existing_path = source/"scores.json"
    sha = hashlib.sha256(existing_path.read_bytes()).hexdigest()
    existing = {(r["group"], r["load_N"]): r for r in read(existing_path)["episodes"] if r["load_N"] < 0}
    work = []
    for setting in SETTINGS:
        if read(folder/setting/"manifest.json")["scores_sha256"] != sha:
            raise RuntimeError(f"Invalid replay manifest {setting}")
        for group, dose in existing:
            name = f"{group}_{dose:+.3f}.json"
            work.append((setting, folder/setting/name, source/"replays"/setting/name))
    with ProcessPoolExecutor(max_workers=workers) as pool:
        rows = list(pool.map(compare, work))
    for r in rows:
        truth = [f["truth_N"] for f in r["frames"]]
        old = existing[r["group"], r["load_N"]]
        if truth != old["physx_N"][r["setting"]]:
            raise RuntimeError("Archived labels differ")
        clocks = force_clocks(truth, HORIZON)
        loss = clocks["loss"]
        r["actual_capture"], r["actual_loss"] = clocks["capture"], loss
        r["actual_first_moving_load_after_loss"] = None if loss is None else next(
            (i for i in range(loss+1, HORIZON+1) if truth[i-1][1] > THRESHOLD_N), None)
        r["baseline_capture"] = old["forecasts"]["baseline"]["clocks"]["capture"]
    stats = {setting: summarize([r for r in rows if r["setting"] == setting]) for setting in SETTINGS}
    consensus = {}
    for method in METHODS:
        counts = dict(tp=0, fp=0, tn=0, fn=0, unknown=0)
        for group, dose in existing:
            trials = [r for r in rows if (r["group"], r["load_N"]) == (group, dose)]
            predicted = {r["predicted_capture"][method] is not None for r in trials}
            truth = existing[group, dose]["actual"]["capture"]["truth"]
            if len(predicted) != 1 or truth is None or (predicted == {False} and any(
                    f["forecasts_N"][method] is None for r in trials for f in r["frames"])):
                counts["unknown"] += 1
                continue
            hit = predicted.pop()
            counts["tp" if truth and hit else "fn" if truth else "fp" if hit else "tn"] += 1
        consensus[method] = counts
    return dict(by_solver=stats, consensus=consensus, episodes=rows, source_sha256=sha)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    for key in ("folder", "source"):
        parser.add_argument(key, type=Path)
    parser.add_argument("--workers", type=int, default=4)
    args = parser.parse_args()
    result = run(args.folder, args.source, args.workers)
    with (args.folder/"scores.json").open("x", encoding="utf-8") as output:
        json.dump(result, output, indent=2)
    print(json.dumps({key: result[key] for key in ("consensus", "by_solver")}, indent=2))
