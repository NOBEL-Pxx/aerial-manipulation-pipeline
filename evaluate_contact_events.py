"""Freeze paired contact-response predictions and score isolated PhysX trials."""

import argparse
import hashlib
import json
from pathlib import Path


HORIZONS = (9, 18, 30)
LOADS = (-.16, .16)
THRESHOLD = .01


def events(forces):
    traces = {
        "second_arrival": [fixed > THRESHOLD for fixed, _ in forces],
        "first_unload": [moving <= THRESHOLD for _, moving in forces],
        "bilateral": [min(pair) > THRESHOLD for pair in forces],
    }
    event = {name: next((index + 1 for index in range(2, len(trace))
                         if all(trace[index-2:index+1])), None)
             for name, trace in traces.items()}
    loss = event["first_unload"]
    event["first_recontact"] = None if loss is None else next(
        (index + 1 for index in range(loss + 2, len(forces))
         if all(forces[k][1] > THRESHOLD for k in range(index-2, index+1))), None)
    return event


def usable(trial):
    return trial["rows"][:-1] if trial["aborted"] else trial["rows"]


def vote(onset, available, horizon):
    return True if onset is not None and onset <= horizon else False if available >= horizon else None


def freeze(source):
    data = source.read_bytes()
    frozen = {"calibration_sha256": hashlib.sha256(data).hexdigest(), "trials": {}}
    for mode, group in json.loads(data).items():
        calibration = {x["load_N"]: x for x in group["calibration"] if x["match"]["valid"]}
        nominal = calibration[0.]
        for load in LOADS:
            dose = -.20 if load < 0 else .20
            fraction = load / dose
            pairs = zip(usable(nominal), usable(calibration[dose]))
            forces = [[base + fraction*(changed-base)
                       for base, changed in zip(a["force_N"], b["force_N"], strict=True)]
                      for a, b in pairs]
            times = events(forces)
            spec = group["model"]
            scores = {}
            for h in HORIZONS:
                gaps = [] if spec is None else [b + load*a for b, a in spec["coefficients"][:h]]
                crossing = next((i+1 for i in range(2, len(gaps))
                                 if max(gaps[i-2:i+1]) <= spec["threshold_m"]), None)
                scores[h] = dict(overlap=vote(times["bilateral"], len(forces), h),
                                 second_only=vote(times["second_arrival"], len(forces), h),
                                 gap=vote(crossing, len(gaps), h),
                                 nominal=nominal["onset"] is not None and nominal["onset"] <= h)
            key = f"{mode}_{load:+.2f}"
            frozen["trials"][key] = dict(mode=mode, load_N=load, predicted_events=times,
                                          frames_available=len(forces), predicted_forces_N=forces,
                                          scores=scores)
    return frozen


def score(frozen, folder):
    cases = {}
    counts = {model: dict(available=0, correct=0, false_positive=0, false_negative=0)
              for model in ("overlap", "second_only", "gap", "nominal")}
    common = dict.fromkeys(counts, 0)
    common_size = 0
    eligible = 0
    for key, expected in frozen["trials"].items():
        path = folder / key / "isolated.json"
        if not path.is_file():
            cases[key] = {"missing": True}
            continue
        measured = json.loads(path.read_bytes())
        if not measured["match"]["valid"]:
            cases[key] = {"match": measured["match"]}
            continue
        if (expected["mode"], expected["load_N"]) != (measured["mode"], measured["load_N"]):
            raise ValueError(f"Trial metadata mismatch in {path}")
        actual = events([row["force_N"] for row in usable(measured)])
        if actual["bilateral"] != measured["onset"]:
            raise ValueError(f"Event recomputation disagrees with simulator in {path}")
        errors = {name: predicted - actual[name] for name, predicted in expected["predicted_events"].items()
                  if predicted is not None and actual[name] is not None}
        cases[key] = dict(actual=actual, predicted=expected["predicted_events"],
                          error_frames=errors, aborted=measured["aborted"], match=measured["match"])
        for h, models in expected["scores"].items():
            eligible += 1
            label = actual["bilateral"] is not None and actual["bilateral"] <= int(h)
            covered = all(prediction is not None for prediction in models.values())
            common_size += covered
            for model, prediction in models.items():
                if prediction is None:
                    continue
                tally = counts[model]
                tally["available"] += 1
                tally["correct"] += prediction == label
                tally["false_positive"] += prediction and not label
                tally["false_negative"] += not prediction and label
                if covered:
                    common[model] += prediction == label
    return dict(eligible_windows=eligible, common_windows=common_size,
                common_correct=common, counts=counts, cases=cases)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    commands = parser.add_subparsers(dest="command", required=True)
    build = commands.add_parser("freeze")
    build.add_argument("calibration", type=Path)
    evaluate = commands.add_parser("score")
    evaluate.add_argument("predictions", type=Path)
    evaluate.add_argument("measurements", type=Path)
    for command in (build, evaluate):
        command.add_argument("output", type=Path)
    args = parser.parse_args()
    result = (freeze(args.calibration) if args.command == "freeze"
              else score(json.loads(args.predictions.read_bytes()), args.measurements))
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(result, stream, indent=2)
    if args.command == "score":
        print(json.dumps(result, indent=2))
