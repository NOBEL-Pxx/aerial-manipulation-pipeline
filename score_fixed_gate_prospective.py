"""Score three frozen models on new independently approached first touches."""

import argparse
import hashlib
import json
from pathlib import Path

from compare_contact_boundary_models import SETTINGS, boundary, read
from repair_fixed_arrival import schedule
from score_independent_approaches import batches, boundary_metrics
from validate_fixed_arrival import score


MODEL = "fixed_gate_ordinary"


def verify_frozen(folder):
    lock = read(folder/"freeze.json")
    for path, expected in lock.items():
        if hashlib.sha256(Path(path).read_bytes()).hexdigest() != expected:
            raise RuntimeError(f"Frozen input changed: {path}")
    return lock


def run(folder):
    lock = verify_frozen(folder)
    replays = folder/"replays"
    manifests = [read(replays/setting/"manifest.json") for setting in SETTINGS]
    groups, doses = manifests[0]["accepted_approach_sha256"], manifests[0]["doses_N"]
    if any(m["accepted_approach_sha256"] != groups or m["doses_N"] != doses for m in manifests):
        raise RuntimeError("Solver replay manifests disagree")
    for group, sha in groups.items():
        if hashlib.sha256((folder/group/"summary.json").read_bytes()).hexdigest() != sha:
            raise RuntimeError(f"Capture changed: {group}")
    old = read(Path("results/fixed_arrival_holdout/frozen_fixed_heads.json"))["heads"]
    repair = read(Path("results/fixed_arrival_repair/frozen.json"))["heads"]
    residuals = read(Path("results/contact_modes_ablation/frozen_models.json"))
    transitions = read(Path("results/contact_transition_holdout/frozen_transition_models.json"))
    prior = score(replays, doses, residuals, transitions, old, batches(replays, groups, doses, "test"))
    current = score(replays, doses, residuals, transitions, repair,
                    batches(replays, groups, doses, "test"), schedule=schedule)
    models = ("global_ordinary", "prior_gate", "repaired_gate")
    combined = []
    for p, r in zip(prior["episodes"], current["episodes"], strict=True):
        if (p["group"], p["load_N"]) != (r["group"], r["load_N"]):
            raise RuntimeError("Mismatched scoring order")
        cells = {}
        for metric, row in p["cells"].items():
            values = row["predicted_frames"]
            cells[metric] = dict(truth=row["truth"], actual_frame=row["actual_frame"], predicted_frames={
                "global_ordinary": values.get("global_ordinary"), "prior_gate": values.get(MODEL),
                "repaired_gate": r["cells"][metric]["predicted_frames"].get(MODEL)})
        combined.append(dict(group=p["group"], load_N=p["load_N"], cells=cells))
    retained = boundary_metrics(current)
    old_retained = boundary_metrics(prior)
    n = len(retained["critical_success"])
    scope = len({row["group"] for row in retained["critical_success"]})
    metrics = {
        "global_ordinary": prior["stats"]["capture"]["models"]["global_ordinary"],
        "prior_gate": prior["stats"]["capture"]["models"][MODEL],
        "repaired_gate": current["stats"]["capture"]["models"][MODEL],
    }
    brackets = {}
    for group in groups:
        brackets[group] = {}
        for sign in (-1, 1):
            rows = [r for r in combined if r["group"] == group and r["load_N"]*sign > 0
                    and r["cells"]["capture"]["truth"] is not None]
            actual = boundary(rows, lambda r: r["cells"]["capture"]["truth"])
            estimates = {}
            for model in models:
                estimate = boundary(rows, lambda r: r["cells"]["capture"]["predicted_frames"][model] is not None)
                if actual["status"] == estimate["status"] == "bracketed":
                    estimate["midpoint_error_N"] = estimate["midpoint_N"] - actual["midpoint_N"]
                estimates[model] = estimate
            brackets[group][str(sign)] = dict(actual=actual, estimates=estimates)
    missing = prior["failures"] + current["failures"]
    gate = (not missing and scope>=2 and retained["critical_success_retained"][MODEL]==n
            and metrics["repaired_gate"]["fp"] < metrics["global_ordinary"]["fp"])
    return dict(freeze=lock, accepted=list(groups), excluded=manifests[0]["excluded_approaches"],
                pass_gate=gate, scope_groups_with_critical=scope, total=len(combined),
                eligible=current["stats"]["capture"]["eligible"], metrics=metrics,
                critical_cases=retained["critical_success"], critical_retained={
                    "global_ordinary": old_retained["critical_success_retained"]["global_ordinary"],
                    "prior_gate": old_retained["critical_success_retained"][MODEL],
                    "repaired_gate": retained["critical_success_retained"][MODEL]},
                brackets=brackets, rollout_failures=missing, prospective=dict(episodes=combined))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("folder", type=Path)
    args = parser.parse_args()
    data = run(args.folder)
    with (args.folder/"scores.json").open("x", encoding="utf-8") as stream:
        json.dump(data, stream, indent=2)
    for key in ("accepted", "excluded", "pass_gate", "total", "eligible", "metrics", "critical_retained"):
        print(key, data[key])
