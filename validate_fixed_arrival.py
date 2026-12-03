"""Fixed-finger arrival/release prediction with a shared force eligibility gate."""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.special import expit

from compare_contact_boundary_models import features, forces, load_split, physical, read
from compare_contact_mode_graphs import predict, test_sets
from validate_contact_transitions import FRESH_DOSES, fit_logistic, independent


DOSES = (-.144, -.140, .140, .144)
METRICS = ("fixed_arrival", "fixed_sustained", "capture")


def head_inputs(case, base):
    x, _, _ = features(case, base)
    witness = case["initial"]["system"]["witnesses"][1]
    # The frozen-contact rollout gap is column 3, in metres. Differentiate
    # that forecast against the actual first-touch witness, not future PhysX.
    speed = np.diff(np.r_[witness["separation_m"], base[:, 3]])/case["dt"]
    return np.column_stack((x, speed, np.full(len(x), witness["relative_normal_velocity_m_s"])))


def fit(training, cases_iterator=None):
    data = {"arrival": ([], []), "release": ([], [])}
    failures = []
    for cases in (load_split(training, "train") if cases_iterator is None else cases_iterator):
        if not all(c["trial"]["match"]["valid"] for c in cases):
            continue
        case = cases[0]
        base = physical(case, failures)
        if base is None:
            continue
        bearing, age = False, 0
        for step, row in zip(head_inputs(case, base), forces(case)):
            now = row[0] > .01
            age += 1
            rows, labels = data["release" if bearing else "arrival"]
            rows.append(np.r_[step, age/30])
            labels.append(now != bearing)
            if now != bearing:
                bearing, age = now, 0
    return {k: fit_logistic(*v) for k,v in data.items()}


def bearing_schedule(x, heads):
    bearing, survival, age = False, 1., 0
    history = []
    for step in x:
        age += 1
        head = heads["release" if bearing else "arrival"]
        z = np.r_[1., (np.r_[step, age/30]-head["mean"])/head["scale"]]
        survival *= 1-float(expit(z@head["weights"]))
        if 1-survival >= .5:
            bearing, survival, age = not bearing, 1., 0
        history.append(bearing)
    return np.asarray(history, dtype=bool)


def event_times(trace, fixed=None):
    f = np.asarray(trace).reshape(-1, 2)
    fixed = f[:,0] > .01 if fixed is None else fixed
    return dict(
        fixed_arrival=next((i+1 for i,v in enumerate(fixed) if v), None),
        fixed_sustained=next((i+3 for i in range(len(fixed)-2) if all(fixed[i:i+3])), None),
        capture=next((i+3 for i in range(len(f)-2) if (f[i:i+3] > .01).all()), None))


def truth(cases, metric):
    values, times = [], []
    for case in cases:
        if not case["trial"]["match"]["valid"]:
            return None, None
        trace = forces(case)
        clock = event_times(trace)[metric]
        values.append(True if clock is not None else False if len(trace)>=30 else None)
        times.append(clock)
    if len(set(values)) != 1 or values[0] is None:
        return None, None
    return values[0], None if times[0] is None else float(np.median(times))


def score(folder, doses, residuals, transitions, heads, cases_iterator=None,
          schedule=bearing_schedule):
    stats = {key: dict(eligible=0, models={}) for key in METRICS}
    episodes, failures = [], []
    for cases in (test_sets(folder, doses) if cases_iterator is None else cases_iterator):
        case = cases[0]
        base = physical(case, failures)
        predicted, gate = {}, None
        if base is not None:
            ordinary = predict(case, base, residuals)["global_ordinary"]
            graph_force, mode, _ = independent(case, base, residuals, transitions)
            x, _, _ = features(case, base)
            z = np.column_stack((np.ones(len(x)), (x-residuals["mean"])/residuals["scale"]))
            weights = np.asarray(residuals["weights"]["mode_ordinary"])[mode]
            plain = np.maximum(base[:,1:3]+np.einsum("ti,tij->tj", z, weights), 0.)
            plain[np.asarray(mode)==1,1] = np.minimum(plain[np.asarray(mode)==1,1], .01)
            gate = schedule(head_inputs(case, base), heads)
            predicted = {"global_ordinary": event_times(ordinary),
                         "independent_ungated": event_times(graph_force)}
            for key, trace in (("fixed_gate_ordinary", plain), ("fixed_gate_graph", graph_force.copy())):
                trace[~gate,0] = 0.
                predicted[key] = event_times(trace, fixed=gate)
        cells = {}
        for metric in METRICS:
            actual, time = truth(cases, metric)
            cells[metric] = dict(truth=actual, actual_frame=time,
                                 predicted_frames={k: v[metric] for k,v in predicted.items()})
            if actual is None:
                continue
            row = stats[metric]
            row["eligible"] += 1
            for key, prediction in predicted.items():
                clock = prediction[metric]
                m = row["models"].setdefault(key, dict(tp=0, tn=0, fp=0, fn=0, timing=[]))
                m["tp" if actual and clock is not None else "fn" if actual else
                  "fp" if clock is not None else "tn"] += 1
                if actual and clock is not None:
                    m["timing"].append(abs(clock-time))
        episodes.append(dict(group=case["group"], load_N=case["load_N"], cells=cells,
                             bearing_by_frame=None if gate is None else gate.tolist()))
    for metric in stats.values():
        for m in metric["models"].values():
            m["correct"] = m["tp"]+m["tn"]
            m["n"] = sum(m[k] for k in ("tp","tn","fp","fn"))
            m["timing_mae_frames"] = float(np.mean(m["timing"])) if m["timing"] else None
    return dict(stats=stats, episodes=episodes, failures=failures)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    for name in ("training", "residuals", "prior", "fresh"):
        parser.add_argument(name, type=Path)
    args = parser.parse_args()
    residual_path = args.residuals/"frozen_models.json"
    transition_path = args.prior/"frozen_transition_models.json"
    residuals, transitions = read(residual_path), read(transition_path)
    heads = fit(args.training)
    with (args.fresh/"frozen_fixed_heads.json").open("x", encoding="utf-8") as stream:
        json.dump(dict(heads=heads, sha256={p.name: hashlib.sha256(p.read_bytes()).hexdigest()
                   for p in (residual_path, transition_path, Path(__file__))}), stream, indent=2)
    result = dict(fresh=score(args.fresh, DOSES, residuals, transitions, heads),
                  prior=score(args.prior, FRESH_DOSES, residuals, transitions, heads))
    with (args.fresh/"scores.json").open("x", encoding="utf-8") as stream:
        json.dump(result, stream, indent=2)
    for name, dataset in result.items():
        for key, metric in dataset["stats"].items():
            print(name, key, metric["eligible"],
                  {m: (v["tp"], v["fp"], v["fn"], v["tn"]) for m,v in metric["models"].items()})
