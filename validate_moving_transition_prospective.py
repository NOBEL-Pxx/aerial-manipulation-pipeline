"""Freeze and test a moving-finger state model with a shared ordinary force residual."""

import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.special import expit

from compare_contact_boundary_models import SETTINGS, boundary, features, forces, load_split, physical, read
from compare_contact_mode_graphs import ContactState
from repair_fixed_arrival import schedule
from score_fixed_gate_prospective import verify_frozen
from score_independent_approaches import batches
from validate_contact_transitions import fit_logistic, force_clocks, independent
from validate_fixed_arrival import event_times, head_inputs


ROOT = Path("results")
SOURCE = ROOT/"moving_transition_prospective"
PRIOR = ROOT/"fixed_gate_prospective"
RESIDUAL = ROOT/"contact_modes_ablation/frozen_models.json"
TRANSITIONS = ROOT/"contact_transition_holdout/frozen_transition_models.json"
FIXED = ROOT/"fixed_arrival_repair/frozen.json"
PROTOCOL = Path("research/活动指状态转移独立留出协议_2026-11-13.md")
EVENTS = ("loss", "recontact", "capture")
HORIZON = 30
THRESHOLD = .01


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def save(path, value):
    with path.open("x", encoding="utf-8") as file:
        json.dump(value, file, indent=2)


def inputs(case, base):
    x, _, _ = features(case, base)
    return np.column_stack((x[:, [0, 2, 3, 4, 5, 6, 7, 8, 9]],
                            base[:, [1, 2, 3, 4, 5, 7]]))


def hazard_input(row, age):
    return np.r_[row, age/HORIZON]


def transition_prediction(x, heads):
    mode, age, survival = 0, 0, 1.
    modes = []
    clocks = dict(loss=None, recontact=None)
    for frame, step in enumerate(x, 1):
        age += 1
        key = "recontact" if mode == 1 else "loss"
        if age >= 3:
            head = heads[key]
            normalized = (hazard_input(step, age)-head["mean"])/head["scale"]
            survival *= 1-float(expit(np.r_[1., normalized]@head["weights"]))
            if 1-survival >= .5:
                mode = 2 if key == "recontact" else 1
                if clocks[key] is None:
                    clocks[key] = frame
                age, survival = 0, 1.
        modes.append(mode)
    return np.asarray(modes), clocks


def consensus(cases, event):
    traces = [forces(case) for case in cases]
    if any(not case["trial"]["match"]["valid"] or len(t) != HORIZON
           for case, t in zip(cases, traces, strict=True)):
        return dict(truth=None, frame=None, solver_frames={})
    clocks = {case["setting"]: force_clocks(t, HORIZON)[event]
              for case, t in zip(cases, traces, strict=True)}
    positive = [t for t in clocks.values() if t is not None]
    label = None if 0 < len(positive) < len(cases) else bool(positive)
    return dict(truth=label, frame=float(np.median(positive)) if label else None, solver_frames=clocks)


def development():
    historical = [(f"grid/{cases[0]['group']}", cases)
                  for cases in load_split(ROOT/"contact_boundary_grouped_v2", "train")]
    for prefix, folder, split in (("independent", ROOT/"independent_approaches/replays", "train"),
                                  ("previous_prospective", PRIOR/"replays", "test")):
        manifest = read(folder/"default/manifest.json")
        historical.extend((f"{prefix}/{cases[0]['group']}", cases) for cases in batches(
            folder, manifest["accepted_approach_sha256"], manifest["doses_N"], split))
    for group, cases in historical:
        if not all(c["trial"]["match"]["valid"] and len(forces(c)) == HORIZON for c in cases):
            continue
        base = physical(cases[0], [])
        if base is not None and len(base) == HORIZON:
            yield group, cases, base


def fit(development_rows):
    risk = {key: ([], []) for key in EVENTS[:2]}
    for _, cases, base in development_rows:
        case = cases[0]
        state, age = ContactState(), 0
        for step, (_, moving) in zip(inputs(case, base), forces(case), strict=True):
            before = state.mode
            state.update(moving)
            age += 1
            if age >= 3:
                key = "recontact" if before == 1 else "loss"
                risk[key][0].append(hazard_input(step, age))
                risk[key][1].append(state.mode != before)
            if state.mode != before:
                age = 0
    return {key: fit_logistic(*rows) for key, rows in risk.items()}


def ordinary_force(case, base, modes, residual, fixed):
    x, _, _ = features(case, base)
    z = np.column_stack((np.ones(len(x)), (x-residual["mean"])/residual["scale"]))
    weights = np.asarray(residual["weights"]["mode_ordinary"])[modes]
    trace = np.maximum(base[:, 1:3]+np.einsum("ti,tij->tj", z, weights), 0.)
    trace[modes == 1, 1] = np.minimum(trace[modes == 1, 1], THRESHOLD)
    trace[~fixed, 0] = 0.
    return trace


def predictions(case, base, heads, old, residual, fixed_heads):
    _, old_modes, old_clocks = independent(case, base, residual, old)
    new_modes, new_clocks = transition_prediction(inputs(case, base), heads)
    gate = schedule(head_inputs(case, base), fixed_heads)
    result = {}
    for key, modes, clocks in (("baseline", np.asarray(old_modes), old_clocks),
                               ("candidate", new_modes, new_clocks)):
        trace = ordinary_force(case, base, modes, residual, gate)
        result[key] = dict(clocks=dict(**clocks, **event_times(trace, fixed=gate)),
                           modes=modes.tolist(), force_N=trace.tolist())
    return result


def episode(group, cases, base, heads, old, residual, fixed):
    case = cases[0]
    return dict(group=group, load_N=case["load_N"],
                actual={event: consensus(cases, event) for event in EVENTS},
                forecasts=predictions(case, base, heads, old, residual, fixed),
                physx_N={c["setting"]: forces(c) for c in cases})


def summarize(rows, event):
    eligible = [r for r in rows if r["actual"][event]["truth"] is not None]
    positive_groups = sorted({r["group"] for r in eligible if r["actual"][event]["truth"]})
    result = dict(eligible=len(eligible), positive_groups=positive_groups, models={})
    shared = [r for r in eligible if r["actual"][event]["truth"] and
              all(v["clocks"][event] is not None for v in r["forecasts"].values())]
    for model in ("baseline", "candidate"):
        counts = dict(tp=0, tn=0, fp=0, fn=0)
        for r in eligible:
            label = r["actual"][event]["truth"]
            hit = r["forecasts"][model]["clocks"][event] is not None
            counts["tp" if label and hit else "fn" if label else "fp" if hit else "tn"] += 1
        errors = [abs(r["forecasts"][model]["clocks"][event]-r["actual"][event]["frame"]) for r in shared]
        result["models"][model] = dict(**counts, common_tp_mae_frames=float(np.mean(errors)) if errors else None)
    result["common_tp"] = len(shared)
    return result


def freeze():
    verify_frozen(PRIOR)
    data = list(development())
    groups = Counter(group for group, _, _ in data)
    old, residual, fixed = read(TRANSITIONS), read(RESIDUAL), read(FIXED)["heads"]
    validation = []
    for holdout in groups:
        heads = fit(row for row in data if row[0] != holdout)
        validation.extend(episode(group, cases, base, heads, old, residual, fixed)
                          for group, cases, base in data if group == holdout)
    heads = fit(data)
    files = (Path(__file__), PROTOCOL, TRANSITIONS, RESIDUAL, FIXED, PRIOR/"freeze.json",
             Path("replay_contact_event_window.py"), Path("contact_boundary_protocol.py"))
    save(SOURCE/"freeze.json", dict(heads=heads, development_groups=groups,
         provenance={str(p): digest(p) for p in files},
         development_leave_one_group_out={event: summarize(validation, event) for event in EVENTS}))
    print("Frozen groups", groups)
    print("Development leave-one-group-out", {event: summarize(validation, event) for event in EVENTS})


def evaluate():
    verify_frozen(PRIOR)
    frozen = read(SOURCE/"freeze.json")
    for path, sha in frozen["provenance"].items():
        if digest(path) != sha:
            raise RuntimeError(f"Frozen file changed: {path}")
    replays = SOURCE/"replays"
    manifests = [read(replays/s/"manifest.json") for s in SETTINGS]
    first = manifests[0]
    groups, doses = first["accepted_approach_sha256"], first["doses_N"]
    expected_collector = digest("collect_contact_boundary.py")
    expected_protocol = digest("contact_boundary_protocol.py")
    for setting, m in zip(SETTINGS, manifests, strict=True):
        if (m["accepted_approach_sha256"], m["doses_N"], m["setting"],
            m["collector_sha256"], m["protocol_sha256"]) != (
                groups, doses, setting, expected_collector, expected_protocol):
            raise RuntimeError(f"Replay manifest mismatch: {setting}")
    for group, sha in groups.items():
        if digest(SOURCE/group/"summary.json") != sha:
            raise RuntimeError(f"Snapshot changed: {group}")
    old, residual, fixed = read(TRANSITIONS), read(RESIDUAL), read(FIXED)["heads"]
    rows, failed = [], []
    for cases in batches(replays, groups, doses, "test"):
        case = cases[0]
        base = physical(case, [])
        if base is None or len(base) != HORIZON:
            failed.append([case["group"], case["load_N"]])
            continue
        rows.append(episode(case["group"], cases, base, frozen["heads"], old, residual, fixed))
    critical, brackets, by_group = [], {}, {}
    for group in groups:
        by_group[group] = {event: summarize([r for r in rows if r["group"] == group], event) for event in EVENTS}
        for sign in (-1, 1):
            signed = sorted((r for r in rows if r["group"] == group and r["load_N"]*sign > 0
                             and r["actual"]["capture"]["truth"] is not None), key=lambda r: abs(r["load_N"]))
            brackets[f"{group}/{sign}"] = dict(
                actual=boundary(signed, lambda r: r["actual"]["capture"]["truth"]),
                **{model: boundary(signed, lambda r: r["forecasts"][model]["clocks"]["capture"] is not None)
                   for model in ("baseline", "candidate")})
            pairs = [(a,b) for a,b in zip(signed, signed[1:])
                     if a["actual"]["capture"]["truth"] and not b["actual"]["capture"]["truth"]]
            if pairs:
                a, b = pairs[-1]
                critical.append(dict(group=group, load_N=a["load_N"], next_failure_N=b["load_N"],
                     **{model: a["forecasts"][model]["clocks"]["capture"] for model in ("baseline", "candidate")}))
    metrics = {event: summarize(rows, event) for event in EVENTS}
    signed = {str(sign): summarize([r for r in rows if r["load_N"]*sign > 0], "capture") for sign in (-1, 1)}
    negative_groups = {r["group"] for r in critical if r["load_N"] < 0}
    negative = signed["-1"]["models"]
    passed = (not failed and len(negative_groups) >= 2 and all(r["candidate"] is not None for r in critical)
              and negative["candidate"]["fp"] < negative["baseline"]["fp"])
    result = dict(accepted=list(groups), excluded=first["excluded_approaches"], metrics=metrics,
                  by_group=by_group, capture_by_sign=signed, critical=critical, brackets=brackets,
                  capture_passed=passed, failed_rollouts=failed, episodes=rows)
    save(SOURCE/"scores.json", result)
    for name in ("accepted", "excluded", "metrics", "capture_by_sign", "critical", "capture_passed"):
        print(name, result[name])


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("operation", choices=("freeze", "evaluate"))
    (freeze if parser.parse_args().operation == "freeze" else evaluate)()
