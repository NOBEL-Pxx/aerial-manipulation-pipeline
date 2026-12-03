"""Fit a reduced arrival head while retaining the previously frozen release head."""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.special import expit

from compare_contact_boundary_models import forces, load_split, physical, read
from score_independent_approaches import batches, boundary_metrics
from validate_contact_transitions import fit_logistic
from validate_fixed_arrival import head_inputs, score


# Model inputs were named in compare_contact_boundary_models.features.
ARRIVAL_COLUMNS = (0, 1, 6, 7, 8, 9)


def fit_arrival(groups):
    rows, labels, failures = [], [], []
    for trio in groups:
        if not all(case["trial"]["match"]["valid"] for case in trio):
            continue
        case = trio[0]
        base = physical(case, failures)
        if base is None:
            continue
        x = head_inputs(case, base)
        age, bearing = 0, False
        for step, force in zip(x, forces(case)):
            age += 1
            now = force[0]>.01
            if not bearing:
                rows.append(np.r_[step[list(ARRIVAL_COLUMNS)], age/30])
                labels.append(now)
            if now != bearing:
                age, bearing = 0, now
    return fit_logistic(rows, labels)


def schedule(x, heads):
    bearing, survival, age = False, 1., 0
    history = []
    for step in x:
        age += 1
        head = heads["release" if bearing else "arrival"]
        values = step if bearing else step[list(ARRIVAL_COLUMNS)]
        z = np.r_[1., (np.r_[values, age/30]-head["mean"])/head["scale"]]
        survival *= 1-float(expit(z@head["weights"]))
        if 1-survival >= .5:
            bearing, survival, age = not bearing, 1., 0
        history.append(bearing)
    return np.asarray(history, dtype=bool)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    for k in ("historical", "independent", "old_heads", "residuals", "transitions", "out"):
        parser.add_argument(k, type=Path)
    args = parser.parse_args()
    manifest = read(args.independent/"default/manifest.json")
    groups, doses = manifest["accepted_approach_sha256"], manifest["doses_N"]
    inputs = [*load_split(args.historical, "train"), *batches(args.independent, groups, doses, "train")]
    old = read(args.old_heads)["heads"]
    heads = dict(release=old["release"], arrival=fit_arrival(inputs))
    args.out.mkdir(parents=True, exist_ok=False)
    with (args.out/"frozen.json").open("x", encoding="utf-8") as stream:
        json.dump(dict(heads=heads, columns=ARRIVAL_COLUMNS,
                       independent_training_groups=[g for g in groups if g.startswith("train_")],
                       historical_groups=5, source_sha256={
                           p.name: hashlib.sha256(p.read_bytes()).hexdigest()
                           for p in (args.old_heads, args.residuals, args.transitions, Path(__file__))
                       }), stream, indent=2)
    result = score(args.independent, doses, read(args.residuals), read(args.transitions), heads,
                   batches(args.independent, groups, doses, "test"), schedule=schedule)
    result["boundary"] = boundary_metrics(result)
    with (args.out/"scores.json").open("x", encoding="utf-8") as stream:
        json.dump(result, stream, indent=2)
    print(result["stats"]["capture"])
    print(result["boundary"]["critical_success_retained"])
