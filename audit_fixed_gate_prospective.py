"""Replay frozen predictions and diagnose their errors against saved PhysX traces."""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from compare_contact_boundary_models import SETTINGS, boundary, features, physical, read
from repair_fixed_arrival import schedule
from score_fixed_gate_prospective import verify_frozen
from score_independent_approaches import batches
from validate_contact_transitions import independent
from validate_fixed_arrival import event_times, head_inputs, truth


MODELS = ("ordinary", "graph_on", "graph_off")
THRESHOLD = .01


def gate_force(force, gate):
    trace = force.copy()
    trace[~gate, 0] = 0.
    return trace


def diagnose(case, measured, raw, gate):
    fixed = measured[:, 0] > THRESHOLD
    moving = measured[:, 1] > THRESHOLD
    forecast = gate_force(raw, gate)
    hit = event_times(forecast)["capture"]
    window = slice(hit-3, hit)
    fixed_oracle = gate_force(raw, fixed)
    moving_oracle = forecast.copy()
    moving_oracle[:, 1] = measured[:, 1]
    both_oracle = fixed_oracle.copy()
    both_oracle[:, 1] = measured[:, 1]
    return dict(setting=case["setting"], actual=event_times(measured),
                predicted=event_times(forecast, fixed=gate),
                predicted_force_arrival=event_times(forecast)["fixed_arrival"],
                decision_frames=list(range(hit-2, hit+1)),
                measured_fixed_on=fixed[window].tolist(), measured_moving_on=moving[window].tolist(),
                decision_measured_N=measured[window].tolist(),
                decision_predicted_N=forecast[window].tolist(),
                same_window_gate_replacement_blocks=not fixed[window].all(),
                same_window_moving_replacement_blocks=not moving[window].all(),
                oracle_capture=dict(fixed_mask=event_times(fixed_oracle)["capture"],
                                    moving_force=event_times(moving_oracle)["capture"],
                                    both=event_times(both_oracle)["capture"]),
                measured_impulse_Ns=(measured.sum(axis=0)*case["dt"]).tolist(),
                predicted_impulse_Ns=(forecast.sum(axis=0)*case["dt"]).tolist())


def run(source):
    lock = verify_frozen(source)
    replays = source/"replays"
    manifests = [read(replays/setting/"manifest.json") for setting in SETTINGS]
    groups, doses = manifests[0]["accepted_approach_sha256"], manifests[0]["doses_N"]
    for setting, manifest in zip(SETTINGS, manifests, strict=True):
        if (manifest["setting"], manifest["accepted_approach_sha256"], manifest["doses_N"],
                manifest["collector_sha256"]) != (setting, groups, doses, lock["collect_contact_boundary.py"]):
            raise RuntimeError(f"Replay manifest mismatch for {setting}")
    for group, sha in groups.items():
        if hashlib.sha256((source/group/"summary.json").read_bytes()).hexdigest() != sha:
            raise RuntimeError(f"Capture changed: {group}")
    reference = read(source/"scores.json")
    old_scores = {(r["group"], r["load_N"]): r for r in reference["prospective"]["episodes"]}
    repair = read(Path("results/fixed_arrival_repair/frozen.json"))["heads"]
    residuals = read(Path("results/contact_modes_ablation/frozen_models.json"))
    transitions = read(Path("results/contact_transition_holdout/frozen_transition_models.json"))
    details, false_positives = [], []
    for cases in batches(replays, groups, doses, "test"):
        case = cases[0]
        group, dose = case["group"], case["load_N"]
        base = physical(case, [])
        if base is None or len(base) != 30:
            raise RuntimeError(f"Missing 30-frame forecast for {group} {dose:+.3f}")
        graph_on, modes, clocks = independent(case, base, residuals, transitions)
        modes = np.asarray(modes)
        x, _, _ = features(case, base)
        z = np.column_stack((np.ones(len(x)), (x-residuals["mean"])/residuals["scale"]))
        raw = {"graph_on": graph_on}
        for name in ("ordinary", "graph_off"):
            weights = np.asarray(residuals["weights"][f"mode_{name}"])[modes]
            trace = np.maximum(base[:, 1:3]+np.einsum("ti,tij->tj", z, weights), 0.)
            trace[modes == 1, 1] = np.minimum(trace[modes == 1, 1], THRESHOLD)
            raw[name] = trace
        gate = schedule(head_inputs(case, base), repair)
        forecast = {name: gate_force(raw[name], gate) for name in MODELS}
        old = old_scores[group, dose]
        actual, frame = truth(cases, "capture")
        calls = {name: event_times(trace, fixed=gate) for name, trace in forecast.items()}
        if (actual, frame, calls["ordinary"]["capture"]) != (
                old["cells"]["capture"]["truth"], old["cells"]["capture"]["actual_frame"],
                old["cells"]["capture"]["predicted_frames"]["repaired_gate"]):
            raise RuntimeError(f"Frozen baseline mismatch for {group} {dose:+.3f}")
        observed = {}
        for replay in cases:
            rows = [row for row in replay["trial"]["rows"] if not row["aborted"]]
            if [row["k"] for row in rows] != list(range(1, len(rows)+1)):
                raise RuntimeError("PhysX frames are not contiguous")
            observed[replay["setting"]] = [row["force_N"] for row in rows]
        row = dict(group=group, load_N=dose, truth=actual, actual_frame=frame,
                   predicted=calls, gate=gate.tolist(), mode=modes.tolist(), mode_clocks=clocks,
                   forecast_N={key: value.tolist() for key, value in forecast.items()}, physx_N=observed)
        details.append(row)
        if actual is False and calls["ordinary"]["capture"] is not None:
            diagnostics = [diagnose(replay, np.asarray(observed[replay["setting"]]), raw["ordinary"], gate)
                           for replay in cases]
            false_positives.append(dict(group=group, load_N=dose, by_solver=diagnostics))
    if len(details) != len(old_scores):
        raise RuntimeError("Frozen evaluation cohort changed")
    valid = [r for r in details if r["truth"] is not None]
    metrics, force_errors, brackets = {}, {}, {}
    critical = {(r["group"], r["success_N"]) for r in reference["critical_cases"]}
    for name in MODELS:
        calls = [(r["truth"], r["predicted"][name]["capture"]) for r in valid]
        metrics[name] = {k: sum((y, t is not None) == pair for y, t in calls)
                         for k, pair in dict(tp=(True, True), fp=(False, True),
                                             tn=(False, False), fn=(True, False)).items()}
        metrics[name]["critical_retained"] = sum(
            r["predicted"][name]["capture"] is not None for r in valid
            if (r["group"], r["load_N"]) in critical)
        brackets[name] = {}
        for group in groups:
            for sign in (-1, 1):
                rows = [r for r in valid if r["group"] == group and r["load_N"]*sign > 0]
                brackets[name][f"{group}/{sign}"] = dict(
                    actual=boundary(rows, lambda r: r["truth"]),
                    predicted=boundary(rows, lambda r: r["predicted"][name]["capture"] is not None))
        force_errors[name] = {}
        complete = [r for r in valid if all(len(t)==30 for t in r["physx_N"].values())]
        for setting in SETTINGS:
            errors = [np.abs(np.asarray(r["forecast_N"][name])-np.asarray(r["physx_N"][setting]))
                      for r in complete]
            force_errors[name][setting] = np.concatenate(errors).mean(axis=0).tolist()
    shared_tp = [r for r in valid if r["truth"] and all(
        r["predicted"][name]["capture"] is not None for name in ("ordinary", "graph_on"))]
    timing = {name: float(np.mean([abs(r["predicted"][name]["capture"]-r["actual_frame"])
                                  for r in shared_tp])) for name in ("ordinary", "graph_on")}
    switches = [dict(group=r["group"], load_N=r["load_N"], truth=r["truth"],
                     ordinary=r["predicted"]["ordinary"]["capture"],
                     graph_on=r["predicted"]["graph_on"]["capture"]) for r in valid
                if (r["predicted"]["ordinary"]["capture"] is None) !=
                   (r["predicted"]["graph_on"]["capture"] is None)]
    return dict(total=len(details), eligible=len(valid), metrics=metrics, force_mae_N=force_errors,
                shared_tp=len(shared_tp), shared_tp_timing_mae_frames=timing,
                brackets=brackets, decision_switches=switches, false_positives=false_positives,
                episodes=details, freeze=lock)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("source", type=Path)
    parser.add_argument("out", type=Path)
    args = parser.parse_args()
    result = run(args.source)
    with args.out.open("x", encoding="utf-8") as stream:
        json.dump(result, stream, indent=2)
    for key in ("eligible", "metrics", "force_mae_N", "shared_tp_timing_mae_frames", "decision_switches"):
        print(key, result[key])
