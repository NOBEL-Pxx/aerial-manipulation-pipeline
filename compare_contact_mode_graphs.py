"""Train mode-conditioned graph residuals and isolate their direct load features."""

import argparse
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
import torch

from compare_contact_boundary_models import (
    CHANNELS, EVENTS, HORIZONS, SETTINGS, consensus, events, features, fit_graph,
    forces, load_split, observed_trace, physical, read,
)
from contact_boundary_protocol import GROUPS, split


MODES = ("bearing", "unloaded", "recontact")
NEW_DOSES = (-.148, -.136, .136, .148)
VARIANTS = {
    "global_ordinary": (False, False, True),
    "global_graph_off": (False, True, False),
    "global_graph_on": (False, True, True),
    "mode_ordinary": (True, False, True),
    "mode_graph_off": (True, True, False),
    "mode_graph_on": (True, True, True),
}


class ContactState:
    def __init__(self):
        self.mode = 0
        self.low = self.high = 0

    def update(self, force):
        if force <= .01:
            self.low += 1
            self.high = 0
            if self.low >= 3:
                self.mode = 1
        else:
            self.high += 1
            self.low = 0
            if self.mode == 1 and self.high >= 3:
                self.mode = 2


def modes(trace):
    state = ContactState()
    result = []
    for _, moving in trace:
        result.append(state.mode)
        state.update(moving)
    return np.array(result, dtype=int)


def graph_from_pairs(pairs, core):
    sys.path.insert(0, str(core))
    from module2_control import TIER_OF, estimate_corpus_base_matrices_control

    TIER_OF.update(dict(load=0, object_velocity=1, gripper_velocity=1, guard_target=2,
                        gap=2, support=3, fixed=4, moving=4))
    x = np.asarray(pairs)
    x = (x-x.mean(axis=(0, 1)))/np.maximum(x.std(axis=(0, 1)), 1e-7)
    _, _, g0, g1 = estimate_corpus_base_matrices_control(
        torch.tensor(x[..., None], dtype=torch.float64), CHANNELS)
    adjacency = ((g0.abs() > 0) | (g1.abs() > 0)).numpy()
    mask = adjacency | ((adjacency.astype(int)@adjacency.astype(int)) > 0) | np.eye(len(CHANNELS), dtype=bool)
    return mask, dict(g0=g0.tolist(), g1=g1.tolist())


def fit(folder, core):
    torch.set_num_threads(1)
    cases = [rows[0] for rows in load_split(folder, "train")
             if all(row["trial"]["match"]["valid"] for row in rows)]
    global_mask, global_graph = fit_graph(cases, core)
    global_graph["mask"] = global_mask.tolist()
    zeros = {case["group"]: observed_trace(case) for case in cases if case["load_N"] == 0.}
    pairs = {key: [] for key in MODES}
    episodes = {key: set() for key in MODES}
    groups = {key: set() for key in MODES}
    designs, targets, mode_rows = [], [], []
    failures = []
    for case in cases:
        name, dose = case["group"], case["load_N"]
        observed = np.asarray(forces(case)).reshape(-1, 2)
        phase = modes(observed)
        zero = zeros[name]
        if dose:
            trace = observed_trace(case)
            n = min(len(trace), len(zero), len(phase))
            delta = trace[:n]-zero[:n]
            for index in range(n-1):
                if phase[index] != phase[index+1]:
                    continue
                key = MODES[phase[index]]
                pairs[key].append(delta[index:index+2])
                episodes[key].add((name, dose))
                groups[key].add(name)
        base = physical(case, failures)
        if base is not None and len(observed):
            x, names, sources = features(case, base[:len(observed)])
            designs.append(x)
            targets.append(observed-base[:len(observed), 1:3])
            mode_rows.append(phase)
    x, y, assignment = np.vstack(designs), np.vstack(targets), np.concatenate(mode_rows)
    mean, scale = x.mean(axis=0), np.maximum(x.std(axis=0), 1e-8)
    x = np.column_stack((np.ones(len(x)), (x-mean)/scale))
    masks, graphs = [], {}
    for key in MODES:
        enough = len(episodes[key]) >= 8 and len(groups[key]) >= 3
        if enough:
            mask, graph = graph_from_pairs(pairs[key], core)
        else:
            mask, graph = global_mask, {}
        masks.append(mask)
        graphs[key] = dict(**graph, mask=mask.tolist(), fallback_to_global=not enough,
                           paired_episodes=len(episodes[key]), training_groups=len(groups[key]),
                           same_mode_pairs=len(pairs[key]))
    weights = {}
    for variant, (conditional, constrained, load_on) in VARIANTS.items():
        coefficients = []
        for phase in range(len(MODES) if conditional else 1):
            use = assignment == phase if conditional else np.ones(len(x), dtype=bool)
            if np.count_nonzero(use) < 20:
                raise RuntimeError(f"Insufficient training rows for {variant}/{phase}")
            mask = masks[phase] if conditional else global_mask
            c = np.zeros((x.shape[1], 2))
            for j, node in enumerate((1, 2)):
                selected = [0] + [i+1 for i, s in enumerate(sources)
                    if (load_on if s == 0 else not constrained or s is None or mask[s, node])]
                design = x[use][:, selected]
                penalty = np.diag([0.] + [.1]*(len(selected)-1))
                c[selected, j] = np.linalg.solve(design.T@design+penalty, design.T@y[use, j])
            coefficients.append(c.tolist())
        weights[variant] = coefficients
    return dict(training_groups=[g for g in GROUPS if split(g)=="train"],
                rows_by_mode={m: int(np.count_nonzero(assignment == i)) for i,m in enumerate(MODES)},
                graph_by_mode=graphs, global_graph=global_graph, mean=mean.tolist(), scale=scale.tolist(),
                weights=weights, variants=VARIANTS, features=names, training_failures=failures,
                upstream_sha256=hashlib.sha256((core/"module2_chrono_inspre.py").read_bytes()).hexdigest())


def predict(case, base, frozen, oracle=None):
    x, _, _ = features(case, base)
    x = np.column_stack((np.ones(len(x)), (x-frozen["mean"])/frozen["scale"]))
    results = {"physics": base[:, 1:3]}
    for name, coefficients in frozen["weights"].items():
        coefficient = np.asarray(coefficients)
        state = ContactState()
        trace = []
        for k, (step, force) in enumerate(zip(x, base[:,1:3], strict=True)):
            phase = 0 if len(coefficient)==1 else state.mode if oracle is None else oracle[k]
            prediction = np.maximum(force+step@coefficient[phase], 0.)
            trace.append(prediction)
            state.update(prediction[1])
        results[name] = np.asarray(trace)
    return results


def test_sets(folder, doses):
    for group in GROUPS:
        if split(group) != "test":
            continue
        for dose in doses:
            yield [read(folder/setting/f"{group}_{dose:+.3f}.json") for setting in SETTINGS]


def evaluate(source, doses, frozen):
    scores, details, failures = {}, [], []
    for cases in test_sets(source, doses):
        case = cases[0]
        base = physical(case, failures)
        forecasts, oracle_predictions = {}, {}
        if base is not None:
            forecasts = predict(case, base, frozen)
            observed = forces(case)
            if len(observed) >= len(base):
                oracle_predictions = {k: v for k,v in predict(case, base, frozen, modes(observed)).items()
                                      if k.startswith("mode_")}
        cells = {}
        for h in HORIZONS:
            cells[h] = {}
            for event in EVENTS:
                truth, clock = consensus(cases, h, event)
                row = scores.setdefault(f"{h}_{event}", dict(eligible=0, positive=0, models={}))
                timing = {m: events(f, h)[event] for m,f in forecasts.items()}
                timing.update({f"{m}_oracle": events(f, h)[event] for m,f in oracle_predictions.items()})
                cells[h][event] = dict(truth=truth, actual_frame=clock, predicted_frames=timing)
                if truth is None:
                    continue
                row["eligible"] += 1
                row["positive"] += truth
                for m,t in timing.items():
                    s = row["models"].setdefault(m, dict(tp=0, tn=0, fp=0, fn=0, timing=[]))
                    s["tp" if truth and t is not None else "fn" if truth else
                      "fp" if t is not None else "tn"] += 1
                    if truth and t is not None:
                        s["timing"].append(abs(t-clock))
        details.append(dict(group=case["group"], load_N=case["load_N"], cells=cells))
    for row in scores.values():
        for m in row["models"].values():
            m["correct"] = m["tp"]+m["tn"]
            m["n"] = m["correct"]+m["fp"]+m["fn"]
            m["timing_mae_frames"] = float(np.mean(m["timing"])) if m["timing"] else None
    return dict(scores=scores, trials=details, rollout_failures=failures)


if __name__ == "__main__":
    from contact_boundary_protocol import DOSES

    parser = argparse.ArgumentParser()
    parser.add_argument("training", type=Path)
    parser.add_argument("fresh", type=Path)
    parser.add_argument("--core", type=Path, default=Path.home()/"Downloads/CausalPhi_CVPR/core")
    args = parser.parse_args()
    frozen = fit(args.training, args.core)
    frozen["code_sha256"] = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    with (args.fresh/"frozen_models.json").open("x", encoding="utf-8") as stream:
        json.dump(frozen, stream, indent=2)
    result = dict(fresh=evaluate(args.fresh, NEW_DOSES, frozen), prior=evaluate(args.training, DOSES, frozen))
    with (args.fresh/"scores.json").open("x", encoding="utf-8") as stream:
        json.dump(result, stream, indent=2)
    print(frozen["rows_by_mode"])
    for split_name, data in result.items():
        for key, row in data["scores"].items():
            print(split_name, key, row["eligible"],
                  {m: (v["correct"], v["n"], v["timing_mae_frames"])
                   for m,v in row["models"].items() if not m.endswith("_oracle")})
