"""Independent loss and recontact timing, followed by mode-conditioned force prediction."""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.optimize import minimize
from scipy.special import expit

from compare_contact_boundary_models import HORIZONS, events, features, forces, load_split, physical, read
from compare_contact_mode_graphs import ContactState, NEW_DOSES, predict, test_sets
from contact_boundary_protocol import DOSES


FRESH_DOSES = (-.145, -.139, .139, .145)
TRANSITIONS = ("loss", "recontact")
MODELS = ("global_ordinary", "force_switched_graph", "independent_transitions")


def force_clocks(trace, horizon):
    state = ContactState()
    output = dict(loss=None, recontact=None, capture=events(trace, horizon)["capture"])
    for frame, (_, moving) in enumerate(trace[:horizon], 1):
        before = state.mode
        state.update(moving)
        if before != state.mode:
            event = "loss" if state.mode == 1 else "recontact"
            if output[event] is None:
                output[event] = frame
    return output


def hazard_input(step, age):
    duration = age/30.
    return np.r_[step, duration, duration**2]


def fit_logistic(rows, labels):
    x, y = np.asarray(rows), np.asarray(labels, dtype=float)
    if not len(y) or y.min() == y.max():
        raise RuntimeError("Transition risk set lacks both event outcomes")
    mean, std = x.mean(axis=0), np.maximum(x.std(axis=0), 1e-8)
    z = np.column_stack((np.ones(len(x)), (x-mean)/std))
    penalty = np.r_[0., np.ones(z.shape[1]-1)]

    def objective(beta):
        logits = z@beta
        value = (np.logaddexp(0., logits)-y*logits).sum()+.5*np.sum(penalty*beta**2)
        grad = z.T@(expit(logits)-y)+penalty*beta
        return value, grad

    result = minimize(objective, np.zeros(z.shape[1]), jac=True, method="L-BFGS-B",
                      options={"maxiter": 1000, "gtol": 1e-7})
    if not result.success:
        raise RuntimeError(f"Hazard fit failed: {result.message}")
    return dict(mean=mean.tolist(), scale=std.tolist(), weights=result.x.tolist(),
                risk_rows=len(y), observed_transitions=int(y.sum()))


def fit(source):
    data = {key: ([], []) for key in TRANSITIONS}
    failures = []
    used = 0
    for trio in load_split(source, "train"):
        if not all(row["trial"]["match"]["valid"] for row in trio):
            continue
        case = trio[0]
        base = physical(case, failures)
        if base is None:
            continue
        observed = forces(case)
        x, names, _ = features(case, base[:len(observed)])
        state = ContactState()
        age = 0
        used += 1
        for step, (_, moving) in zip(x, observed, strict=True):
            age += 1
            before = state.mode
            state.update(moving)
            key = "recontact" if before == 1 else "loss"
            if age >= 3:
                data[key][0].append(hazard_input(step, age))
                data[key][1].append(before != state.mode)
            if before != state.mode:
                age = 0
    return dict(hazards={key: fit_logistic(*values) for key, values in data.items()},
                cutoff=.5, minimum_dwell_frames=3, features=names+["mode_age", "mode_age_squared"],
                training_episodes=used, rollout_failures=failures)


def independent(case, base, residuals, frozen):
    x, _, _ = features(case, base)
    z = np.column_stack((np.ones(len(x)), (x-residuals["mean"])/residuals["scale"]))
    beta = np.asarray(residuals["weights"]["mode_graph_on"])
    mode, age, survival = 0, 0, 1.
    trace, phases = [], []
    clocks = dict(loss=None, recontact=None)
    for k, (step, residual_step) in enumerate(zip(x, z, strict=True), 1):
        phases.append(mode)
        force = np.maximum(base[k-1,1:3]+residual_step@beta[mode], 0.)
        if mode == 1:
            force[1] = min(force[1], .01)
        trace.append(force)
        age += 1
        if age < frozen["minimum_dwell_frames"]:
            continue
        key = "recontact" if mode == 1 else "loss"
        head = frozen["hazards"][key]
        z_hazard = np.r_[1., (hazard_input(step, age)-head["mean"])/head["scale"]]
        survival *= 1-float(expit(z_hazard@head["weights"]))
        if 1-survival >= frozen["cutoff"]:
            mode = 2 if key == "recontact" else 1
            if clocks[key] is None:
                clocks[key] = k
            survival, age = 1., 0
    return np.asarray(trace), phases, clocks


def truth(cases, horizon, event):
    values, clocks = [], []
    for case in cases:
        if not case["trial"]["match"]["valid"]:
            return None, None
        trace = forces(case)
        clock = force_clocks(trace, horizon)[event]
        values.append(True if clock is not None else False if len(trace) >= horizon else None)
        clocks.append(clock)
    if len(set(values)) != 1 or values[0] is None:
        return None, None
    return values[0], None if clocks[0] is None else float(np.median(clocks))


def score(folder, doses, residuals, frozen):
    metrics, details, failures = {}, [], []
    impulse_errors = {h: {m: [] for m in MODELS} for h in HORIZONS}
    for cases in test_sets(folder, doses):
        case = cases[0]
        base = physical(case, failures)
        trace = {}
        phase, transition_clocks = [], {}
        if base is not None:
            values = predict(case, base, residuals)
            trace = {"global_ordinary": values["global_ordinary"],
                     "force_switched_graph": values["mode_graph_on"]}
            trace["independent_transitions"], phase, transition_clocks = independent(case, base, residuals, frozen)
        cells = {}
        for h in HORIZONS:
            actual_loss = truth(cases, h, "loss")[0]
            clocks = {m: force_clocks(s, h) for m,s in trace.items()}
            if "independent_transitions" in clocks:
                clocks["independent_transitions"].update({key: value if value is not None and value <= h else None
                                                          for key,value in transition_clocks.items()})
            cells[h] = {}
            for event in ("loss", "recontact", "capture"):
                actual, frame = truth(cases, h, event)
                predictions = {m: prediction[event] for m,prediction in clocks.items()}
                cells[h][event] = dict(truth=actual, actual_frame=frame, predicted_frames=predictions)
                event_keys = [event]
                if event == "recontact" and actual_loss is True:
                    event_keys.append("recontact_given_loss")
                for key in event_keys:
                    row = metrics.setdefault(f"{h}_{key}", dict(eligible=0, positives=0, models={}))
                    if actual is None:
                        continue
                    row["eligible"] += 1
                    row["positives"] += actual
                    for model, estimated in predictions.items():
                        m = row["models"].setdefault(model, dict(tp=0, tn=0, fp=0, fn=0, timing=[]))
                        m["tp" if actual and estimated is not None else "fn" if actual else
                          "fp" if estimated is not None else "tn"] += 1
                        if actual and estimated is not None:
                            m["timing"].append(abs(estimated-frame))
            if all(len(forces(r)) >= h and r["trial"]["match"]["valid"] for r in cases):
                mean_force = np.median(np.asarray([forces(r)[:h] for r in cases]), axis=0)
                for model, estimated in trace.items():
                    impulse_errors[h][model].append(np.abs((estimated[:h]-mean_force).sum(axis=0))
                                                    *case["dt"]*1000)
        details.append(dict(group=case["group"], load_N=case["load_N"], cells=cells,
                            independent_mode_by_frame=phase))
    for row in metrics.values():
        for model in row["models"].values():
            model["correct"] = model["tp"]+model["tn"]
            model["n"] = model["correct"]+model["fp"]+model["fn"]
            model["timing_mae_frames"] = float(np.mean(model["timing"])) if model["timing"] else None
    impulse = {h: {m: dict(n=len(v), fixed_moving_mae_mNs=np.mean(v, axis=0).tolist()) if v else None
                   for m,v in estimates.items()} for h,estimates in impulse_errors.items()}
    return dict(scores=metrics, trials=details, rollout_failures=failures,
                cumulative_force_impulse_errors=impulse)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    for name in ("training", "ablation", "fresh"):
        parser.add_argument(name, type=Path)
    args = parser.parse_args()
    residual_path = args.ablation/"frozen_models.json"
    residuals = read(residual_path)
    frozen = fit(args.training)
    frozen.update(residual_sha256=hashlib.sha256(residual_path.read_bytes()).hexdigest(),
                  code_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
    with (args.fresh/"frozen_transition_models.json").open("x", encoding="utf-8") as stream:
        json.dump(frozen, stream, indent=2)
    output = dict(fresh=score(args.fresh, FRESH_DOSES, residuals, frozen),
                  prior_near_boundary=score(args.ablation, NEW_DOSES, residuals, frozen),
                  prior_full=score(args.training, DOSES, residuals, frozen))
    with (args.fresh/"scores.json").open("x", encoding="utf-8") as stream:
        json.dump(output, stream, indent=2)
    for sample, result in output.items():
        for key, row in result["scores"].items():
            print(sample, key, row["eligible"], row["positives"],
                  {m: (v["correct"], v["timing_mae_frames"]) for m,v in row["models"].items()})
