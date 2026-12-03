"""Evaluate frozen and train-only recalibrated gates on independent approaches."""

import argparse
import hashlib
import json
from pathlib import Path

from compare_contact_boundary_models import SETTINGS, read
from validate_fixed_arrival import fit, score


def batches(folder, groups, doses, split):
    for group in groups:
        if not group.startswith(split + "_"):
            continue
        for dose in doses:
            yield [read(folder/setting/f"{group}_{dose:+.3f}.json") for setting in SETTINGS]


def boundary_metrics(result):
    episodes = result["episodes"]
    groups = sorted({row["group"] for row in episodes})
    short = []
    critical = []
    for row in episodes:
        c = row["cells"]
        if (c["fixed_arrival"]["truth"] is True and c["fixed_sustained"]["truth"] is False
                and c["capture"]["truth"] is False):
            short.append(row)
    for group in groups:
        for sign in (-1, 1):
            rows = sorted((row for row in episodes if row["group"] == group and row["load_N"]*sign > 0
                           and row["cells"]["capture"]["truth"] is not None),
                          key=lambda row: abs(row["load_N"]))
            edges = [(a,b) for a,b in zip(rows, rows[1:])
                     if a["cells"]["capture"]["truth"] and not b["cells"]["capture"]["truth"]]
            if edges:
                a, b = edges[-1]
                critical.append(dict(group=group, success_N=a["load_N"], next_failure_N=b["load_N"],
                    predicted_frames=a["cells"]["capture"]["predicted_frames"]))
    models = result["stats"]["capture"]["models"]
    return dict(short_touch_failures=short, critical_success=critical,
                short_touch_false_positive={key: sum(r["cells"]["capture"]["predicted_frames"].get(key)
                                                      is not None for r in short) for key in models},
                critical_success_retained={key: sum(r["predicted_frames"].get(key) is not None
                                                    for r in critical) for key in models})


def run(folder, capture_folder, old_gates, residuals, transitions):
    manifests = [read(folder/setting/"manifest.json") for setting in SETTINGS]
    accepted = manifests[0]["accepted_approach_sha256"]
    doses = manifests[0]["doses_N"]
    if any(m["accepted_approach_sha256"] != accepted or m["doses_N"] != doses for m in manifests):
        raise RuntimeError("Solver batches differ in their approach split or doses")
    for group, sha in accepted.items():
        if hashlib.sha256((capture_folder/group/"summary.json").read_bytes()).hexdigest() != sha:
            raise RuntimeError(f"Approach provenance changed: {group}")
    if not any(g.startswith("test_") for g in accepted):
        raise RuntimeError("No qualifying test approaches")
    result = dict(accepted_approaches=list(accepted), excluded_approaches=manifests[0]["excluded_approaches"])
    old = score(folder, doses, residuals, transitions, old_gates,
                batches(folder, accepted, doses, "test"))
    result["frozen_prior_gate"] = dict(**old, boundary=boundary_metrics(old))
    if sum(g.startswith("train_") for g in accepted) == 3:
        try:
            recalibrated = fit(folder, batches(folder, accepted, doses, "train"))
        except RuntimeError as exc:
            result["recalibration_unavailable"] = str(exc)
        else:
            model_file = folder/"train_only_fixed_heads.json"
            with model_file.open("x", encoding="utf-8") as stream:
                json.dump(recalibrated, stream, indent=2)
            updated = score(folder, doses, residuals, transitions, recalibrated,
                            batches(folder, accepted, doses, "test"))
            result["train_only_gate"] = dict(**updated, boundary=boundary_metrics(updated))
    else:
        result["recalibration_unavailable"] = "All three registered training approaches are required"
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    for key in ("folder", "capture_folder", "old_gates", "residuals", "transitions"):
        parser.add_argument(key, type=Path)
    args = parser.parse_args()
    result = run(args.folder, args.capture_folder, read(args.old_gates)["heads"],
                 read(args.residuals), read(args.transitions))
    with (args.folder/"scores.json").open("x", encoding="utf-8") as stream:
        json.dump(result, stream, indent=2)
    for key in ("frozen_prior_gate", "train_only_gate"):
        if key in result:
            item = result[key]
            print(key, item["stats"]["capture"])
            print("short_touch", len(item["boundary"]["short_touch_failures"]),
                  item["boundary"]["short_touch_false_positive"])
            print("critical", len(item["boundary"]["critical_success"]),
                  item["boundary"]["critical_success_retained"])
