"""Group-held-out physical and graph-constrained contact response models."""

import argparse
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
import torch

from contact_boundary_physics import rollout
from contact_boundary_protocol import DOSES, GROUPS, split


SETTINGS = ("default", "32_8", "64_16")
HORIZONS = (18, 30)
CHANNELS = ("load", "fixed", "moving", "gap", "object_velocity", "gripper_velocity",
            "guard_target", "support")
EVENTS = ("loss", "capture")


def read(path):
    return json.loads(path.read_bytes())


def events(forces, horizon):
    a = np.asarray(forces[:horizon]).reshape(-1, 2)
    signals = (a[:, 1] <= .01, np.min(a, axis=1) > .01)
    return {key: next((i+3 for i in range(len(s)-2) if all(s[i:i+3])), None)
            for key, s in zip(EVENTS, signals, strict=True)}


def forces(case):
    return [row["force_N"] for row in case["trial"]["rows"] if not row["aborted"]]


def consensus(cases, horizon, event):
    clocks, states = [], []
    for case in cases:
        trial = case["trial"]
        if not trial["match"]["valid"]:
            return None, None
        trace = forces(case)
        t = events(trace, horizon)[event]
        clocks.append(t)
        states.append(True if t is not None else False if len(trace) >= horizon else None)
    if states[0] is None or len(set(states)) != 1:
        return None, None
    return states[0], None if clocks[0] is None else float(np.median(clocks))


def observed_trace(case):
    axis = np.asarray(case["initial"]["load_axis"])
    p = np.asarray(case["trial"]["touch"]["payload"][:3])
    trace = []
    for row, aux in zip(case["trial"]["rows"], case["auxiliary"][1:], strict=True):
        if row["aborted"] or row["gap_m"] is None:
            break
        q = np.asarray(row["obj"])
        trace.append([case["load_N"], *row["force_N"], row["gap_m"],
                      float(axis@(q-p))/case["dt"], aux["gripper_rad_s"],
                      aux["guard_target_rad"], aux["support_force_N"]])
        p = q
    return np.asarray(trace)


def fit_graph(training, core):
    sys.path.insert(0, str(core))
    from module2_control import TIER_OF, estimate_corpus_base_matrices_control

    TIER_OF.update(dict(load=0, object_velocity=1, gripper_velocity=1, guard_target=2,
                        gap=2, support=3, fixed=4, moving=4))
    zeros = {case["group"]: observed_trace(case) for case in training if case["load_N"] == 0.}
    samples = []
    for case in training:
        if case["load_N"] == 0 or case["group"] not in zeros:
            continue
        trace, zero = observed_trace(case), zeros[case["group"]]
        if min(len(trace), len(zero)) >= 18:
            samples.append(trace[:18]-zero[:18])
    if len(samples) < 8:
        raise RuntimeError(f"Only {len(samples)} eligible graph intervention traces")
    samples = np.asarray(samples)
    standardized = (samples-samples.mean(axis=(0, 1)))/np.maximum(samples.std(axis=(0, 1)), 1e-7)
    _, _, g0, g1 = estimate_corpus_base_matrices_control(
        torch.tensor(standardized[..., None], dtype=torch.float64), CHANNELS)
    graph = (g0.abs() > 0).numpy() | (g1.abs() > 0).numpy()
    # Use direct ancestors plus one intermediate mechanism to avoid the
    # fully-connected closure of a time-varying feedback graph.
    mask = graph | ((graph.astype(int)@graph.astype(int)) > 0) | np.eye(len(CHANNELS), dtype=bool)
    return mask, dict(channels=CHANNELS, g0=g0.tolist(), g1=g1.tolist(),
                      paired_intervention_traces=len(samples), reachability_max_hops=2,
                      upstream_sha256=hashlib.sha256((core/"module2_chrono_inspre.py").read_bytes()).hexdigest())


def features(case, physical):
    count = len(physical)
    t = np.arange(1, count+1)/30
    dose = case["load_N"]
    g = case["initial"]
    ctx = [case["yaw_deg"], g["precontact_normal_speed_m_s"],
           g["system"]["witnesses"][1]["separation_m"], case["trial"]["touch_force_N"][1]]
    names = ["time", "time2", "yaw", "speed", "initial_gap", "initial_force",
             "load", "load_abs", "load_time", "abs_load_time", "load_speed", "load_yaw"]
    sources = [None]*6 + [0]*6
    x = np.column_stack((t, t*t, np.broadcast_to(ctx, (count, 4)),
                         np.full(count, dose), np.full(count, abs(dose)), dose*t, abs(dose)*t,
                         np.full(count, dose*ctx[1]), np.full(count, dose*ctx[0])))
    previous = np.vstack((physical[0], physical[:-1]))
    for values, prefix in ((physical, "physics"), (previous, "lag_physics")):
        x = np.column_stack((x, values[:, 1:]))
        names += [f"{prefix}_{c}" for c in CHANNELS[1:]]
        sources += list(range(1, len(CHANNELS)))
    return x, names, sources


def load_split(folder, desired):
    for group in GROUPS:
        if split(group) != desired:
            continue
        for dose in DOSES:
            yield [read(folder/setting/f"{group}_{dose:+.3f}.json") for setting in SETTINGS]


def physical(case, failures):
    if not case["trial"]["match"]["valid"] or "system" not in case["initial"]:
        return None
    try:
        x = rollout(case)
        if not np.isfinite(x).all():
            raise RuntimeError("Nonfinite physical rollout")
        return x
    except (RuntimeError, ValueError, np.linalg.LinAlgError) as exc:
        failures.append(dict(group=case["group"], load=case["load_N"], error=str(exc)))
        return None


def train(folder, core):
    failures = []
    training = [cases[0] for cases in load_split(folder, "train")
                if all(case["trial"]["match"]["valid"] for case in cases)]
    model_mask, graph = fit_graph(training, core)
    design, target, group_rows = [], [], {}
    for case in training:
        base = physical(case, failures)
        if base is None:
            continue
        actual = np.asarray(forces(case)).reshape(-1, 2)
        if not len(actual):
            continue
        x, names, sources = features(case, base[:len(actual)])
        design.append(x)
        target.append(actual-base[:len(actual), 1:3])
        group_rows[case["group"]] = group_rows.get(case["group"], 0)+len(x)
    x, y = np.vstack(design), np.vstack(target)
    mu, sd = x.mean(axis=0), np.maximum(x.std(axis=0), 1e-8)
    z = (x-mu)/sd
    coeff = {}
    for name in ("ordinary", "causalphi_mask"):
        c = np.zeros((len(names)+1, 2))
        for column, node in enumerate((1, 2)):
            selected = [i for i, source in enumerate(sources)
                        if name == "ordinary" or source is None or model_mask[source, node]]
            z_sel = np.column_stack((np.ones(len(z)), z[:, selected]))
            penalty = np.diag([0.] + [.1]*len(selected))
            c[[0]+[i+1 for i in selected], column] = np.linalg.solve(
                z_sel.T@z_sel+penalty, z_sel.T@y[:, column])
        coeff[name] = c.tolist()
    graph["reachable_mask"] = model_mask.tolist()
    return dict(graph=graph, features=names, source_channels=sources,
                mean=mu.tolist(), std=sd.tolist(), weights=coeff,
                training_groups_rows=group_rows, training_episodes=len(design),
                training_rollout_failures=failures)


def boundary(rows, source):
    """Bracket only a measured, monotone success-to-failure transition."""
    values = [(abs(r["load_N"]), source(r)) for r in rows]
    values = [(a, state) for a, state in sorted(values) if state is not None]
    if not values:
        return {"status": "unobserved"}
    states = [state for _, state in values]
    if any(a is False and b is True for a, b in zip(states, states[1:])):
        return {"status": "nonmonotone"}
    if all(states) or not any(states):
        return {"status": "unbracketed"}
    edge = [max(a for a, state in values if state), min(a for a, state in values if not state)]
    return {"status": "bracketed", "bounds_N": edge, "midpoint_N": sum(edge)/2}


def score(folder, frozen):
    predictions = []
    failures = []
    stats = {}
    for cases in load_split(folder, "test"):
        case = cases[0]
        base = physical(case, failures)
        predicted = {}
        if base is not None:
            x, _, _ = features(case, base)
            z = np.column_stack((np.ones(len(x)), (x-frozen["mean"])/frozen["std"]))
            predicted["physics"] = base[:, 1:3]
            for label, weights in frozen["weights"].items():
                predicted[label] = np.maximum(base[:, 1:3]+z@weights, 0.)
        cells = {}
        for horizon in HORIZONS:
            summary = {}
            for event in EVENTS:
                truth, actual_time = consensus(cases, horizon, event)
                key = f"{horizon}_{event}"
                entry = stats.setdefault(key, dict(eligible=0, positive=0, models={}))
                timing = {name: events(force, horizon)[event] for name, force in predicted.items()}
                summary[event] = dict(truth=truth, time=actual_time, forecast_frames=timing)
                if truth is None:
                    continue
                entry["eligible"] += 1
                entry["positive"] += truth
                for name, t in timing.items():
                    outcome = entry["models"].setdefault(name, dict(n=0, tp=0, tn=0, fp=0, fn=0,
                                                                  time_absolute_error_frames=[]))
                    outcome["n"] += 1
                    outcome["tp" if truth and t is not None else "fn" if truth else
                            "fp" if t is not None else "tn"] += 1
                    if truth and t is not None:
                        outcome["time_absolute_error_frames"].append(abs(t-actual_time))
            cells[horizon] = summary
        predictions.append(dict(group=case["group"], load_N=case["load_N"], cells=cells,
                                match_by_setting={r["setting"]: r["trial"]["match"]["valid"] for r in cases}))
    for entry in stats.values():
        for model in entry["models"].values():
            model["accuracy"] = (model["tp"]+model["tn"])/model["n"]
            positive, negative = model["tp"]+model["fn"], model["tn"]+model["fp"]
            model["balanced_accuracy"] = ((model["tp"]/positive+model["tn"]/negative)/2
                                          if positive and negative else None)
    boundaries = {}
    test_groups = [g for g in GROUPS if split(g)=="test"]
    paired = {}
    for horizon in HORIZONS:
        for event in EVENTS:
            paired[f"{horizon}_{event}"] = {}
            for group in test_groups:
                tally = dict(n=0, graph_only_correct=0, ordinary_only_correct=0,
                             both_correct=0, both_wrong=0)
                for row in predictions:
                    if row["group"] != group:
                        continue
                    cell = row["cells"][horizon][event]
                    truth = cell["truth"]
                    models = cell["forecast_frames"]
                    if truth is None or "ordinary" not in models or "causalphi_mask" not in models:
                        continue
                    graph_right = (models["causalphi_mask"] is not None) == truth
                    ordinary_right = (models["ordinary"] is not None) == truth
                    tally["n"] += 1
                    tally["both_correct" if graph_right and ordinary_right else
                          "graph_only_correct" if graph_right else
                          "ordinary_only_correct" if ordinary_right else "both_wrong"] += 1
                paired[f"{horizon}_{event}"][group] = tally
    for group in test_groups:
        boundaries[group] = {}
        for sign in (-1, 1):
            rows = [r for r in predictions if r["group"] == group and r["load_N"]*sign > 0]
            # Compare model brackets on the same adjudicated dose set.
            known = [r for r in rows if r["cells"][30]["capture"]["truth"] is not None]
            actual = boundary(known, lambda r: r["cells"][30]["capture"]["truth"])
            estimates = {}
            for model in ("physics", "ordinary", "causalphi_mask"):
                def outcome(row):
                    values = row["cells"][30]["capture"]["forecast_frames"]
                    return None if model not in values else values[model] is not None

                estimate = boundary(known, outcome)
                if actual["status"] == estimate["status"] == "bracketed":
                    estimate["midpoint_error_N"] = estimate["midpoint_N"]-actual["midpoint_N"]
                estimates[model] = estimate
            boundaries[group][str(sign)] = dict(observed=actual, models=estimates,
                                               adjudicated_doses=len(known))
    return dict(test_groups=test_groups, stats=stats, predictions=predictions,
                boundaries_30=boundaries, paired_graph_vs_ordinary=paired, rollout_failures=failures)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("folder", type=Path)
    parser.add_argument("--core", type=Path, default=Path.home()/"Downloads/CausalPhi_CVPR/core")
    args = parser.parse_args()
    frozen = train(args.folder, args.core)
    frozen["code_sha256"] = {
        path: hashlib.sha256(Path(path).read_bytes()).hexdigest()
        for path in (__file__, "contact_boundary_physics.py", "contact_boundary_protocol.py", "module2_control.py")
    }
    frozen["collection_manifests"] = {setting: read(args.folder/setting/"manifest.json")
                                     for setting in SETTINGS}
    with (args.folder/"frozen_models.json").open("x", encoding="utf-8") as stream:
        json.dump(frozen, stream, indent=2)
    result = score(args.folder, frozen)
    with (args.folder/"scores.json").open("x", encoding="utf-8") as stream:
        json.dump(result, stream, indent=2)
    print(json.dumps(result["stats"], indent=2))
