"""Fit an amplitude selector on development approaches and score a blind holdout."""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np


GRAPH = Path("results/contact_modes_ablation/frozen_models.json")
AMPS = (1.1, 1.2, 1.3, 1.4, 1.7, 2., 2.3, 2.6)
HOLDOUT_AMPS = (1.1, 1.2, 1.3, 1.4, 1.7)
MODELS = ("physics", "ordinary", "graph")
LIMIT = .002
DT = 1/60


def read(path):
    return json.loads(path.read_bytes())


def output(path, value):
    with path.open("x", encoding="utf-8") as stream:
        json.dump(value, stream, indent=2)


def inputs(root, group):
    # The diagnostic run has no correction during the first two loaded frames.
    # Read only the first three pre-step records and first two force observations.
    trace = (read(root/f"{group}_prefix"/"prefix.json") if group.startswith("heldout_")
             else read(root/f"{group}_amp1.1"/"challenge.json"))
    k0, k1, k2 = trace["frames"][:3]
    positions = np.array([k["pre"]["object"][:3] for k in (k0, k1, k2)])
    velocities = np.array([k["pre"]["object"][7:10] for k in (k0, k1, k2)])
    velocities[:, 2] = 0.
    direction = positions[-1]-positions[0]+2*DT*velocities[-1]
    direction[2] = 0.
    norm = np.linalg.norm(direction)
    if norm < .00015:
        raise RuntimeError(f"Direction not observable at prediction time: {group}")
    axis = direction/norm
    initial = float((positions[-1]-positions[0])@axis)
    velocity = float(velocities[-1]@axis)
    force = np.asarray(trace["trial"]["rows"][1]["force_N"])
    # Equations use the measured initial acceleration.
    # The measured finger loads serve only as residual-model inputs.
    acceleration = float((velocities[-1]-velocities[0])@axis/(2*DT))
    return dict(x=initial, v=velocity, force=force.tolist(), acceleration=acceleration,
                source_frame=2)


def physics(observation, amplitude):
    x, v = observation["x"], observation["v"]
    peak = abs(x)
    # Reduced horizontal model. The two-step gripper ramp shifts a unilateral
    # spring-damper boundary against the inferred drift, with 1 mm slack.
    acceleration = max(0., observation["acceleration"])
    correction = amplitude/1000
    for k in range(1, 29):
        v = min(.07, v+DT*acceleration)
        x += DT*v
        boundary = .001 - correction*min(k/2, 1.)
        if x > boundary:
            v -= DT*max(0., 650*(x-boundary)+12*v)
        peak = max(peak, abs(x))
    return peak


def design(observation, amplitude, physical):
    return np.array([amplitude, observation["x"]*1000, observation["v"]*1000,
                     *observation["force"], observation["acceleration"], physical*1000])


def fit(root):
    graph = read(GRAPH)
    # The fixed graph was estimated on paired historical contact interventions.
    # Reuse two-hop reachability to object_velocity, the state integrated into
    # the displacement endpoint. Action and physics output are direct inputs.
    mask = np.asarray(graph["global_graph"]["mask"], dtype=bool)
    graph_columns = [0, 2, 6]
    graph_columns += [column for column, channel in ((1, 3), (3, 1), (4, 2), (5, 0))
                      if mask[channel, 4]]
    rows, targets = [], []
    for group in ("approach_1", "approach_2"):
        observed = inputs(root, group)
        for amp in AMPS:
            base = physics(observed, amp)
            actual = read(root/f"{group}_amp{amp:.1f}"/"summary.json")["closure_peak_travel_mm"]
            rows.append(design(observed, amp, base))
            targets.append(actual-base*1000)
    x, y = np.asarray(rows), np.asarray(targets)
    mean, scale = x.mean(axis=0), np.maximum(x.std(axis=0), 1e-6)
    z = (x-mean)/scale
    fitted = {}
    for mode, columns in (("ordinary", list(range(x.shape[1]))), ("graph", sorted(graph_columns))):
        a = np.column_stack((np.ones(len(z)), z[:, columns]))
        fitted[mode] = dict(columns=columns, coefficients=np.linalg.solve(
            a.T@a+np.diag([0., *([1.]*len(columns))]), a.T@y).tolist())
    output(root/"frozen_prediction.json", dict(mean=mean.tolist(), scale=scale.tolist(),
           fitted=fitted, physics="horizontal unilateral reduced model", amps=HOLDOUT_AMPS,
           graph_sha256=hashlib.sha256(GRAPH.read_bytes()).hexdigest(),
           scorer_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest()))


def forecast(root):
    frozen = read(root/"frozen_prediction.json")
    if hashlib.sha256(Path(__file__).read_bytes()).hexdigest() != frozen["scorer_sha256"]:
        raise RuntimeError("Frozen prediction code changed")
    rows = []
    for group in ("heldout_a", "heldout_b"):
        observed = inputs(root, group)
        for amp in frozen["amps"]:
            base = physics(observed, amp)
            z = (design(observed, amp, base)-frozen["mean"])/frozen["scale"]
            predicted = dict(physics=base*1000)
            for mode, model in frozen["fitted"].items():
                adjustment = float(np.r_[1., z[model["columns"]]]@model["coefficients"])
                predicted[mode] = max(abs(observed["x"])*1000, base*1000+adjustment)
            rows.append(dict(group=group, amplitude_mm=amp, observed=observed, predicted_peak_mm=predicted))
    output(root/"blind_predictions.json", rows)


def score(root):
    rows = read(root/"blind_predictions.json")
    counts = {mode: dict(tp=0, fp=0, tn=0, fn=0, absolute_error_mm=[]) for mode in MODELS}
    for row in rows:
        g, amp = row["group"], row["amplitude_mm"]
        result = read(root/f"{g}_amp{amp:.1f}"/"summary.json")
        actual = result["closure_peak_travel_mm"]
        eligible = result["matched"]["valid"] and not result["aborted"]
        if not eligible:
            raise RuntimeError(f"Unmatched holdout: {g} {amp}")
        row.update(actual_peak_mm=actual, passed=bool(result["passed"]),
                   lift_mm=result.get("lift_mm"), hold_s=result.get("hold_s"))
        for mode in MODELS:
            hit = row["predicted_peak_mm"][mode] < LIMIT*1000
            true = row["passed"]
            key = "tp" if hit and true else "fp" if hit else "fn" if true else "tn"
            counts[mode][key] += 1
            counts[mode]["absolute_error_mm"].append(abs(row["predicted_peak_mm"][mode]-actual))
    for value in counts.values():
        value["mae_mm"] = float(np.mean(value.pop("absolute_error_mm")))
    choices = {}
    for g in ("heldout_a", "heldout_b"):
        group = [r for r in rows if r["group"] == g]
        choices[g] = {mode: next((dict(amplitude_mm=r["amplitude_mm"], passed=r["passed"])
                            for r in group if r["predicted_peak_mm"][mode] < LIMIT*1000), None)
                      for mode in MODELS}
    output(root/"blind_scores.json", dict(rows=rows, metrics=counts, minimum_predicted_safe=choices))
    print(json.dumps(dict(metrics=counts, minimum_predicted_safe=choices), indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("action", choices=("fit", "forecast", "score"))
    parser.add_argument("root", type=Path)
    args = parser.parse_args()
    {"fit": fit, "forecast": forecast, "score": score}[args.action](args.root)
