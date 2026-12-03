"""Freeze a half-amplitude calibration, then score fresh roll doses."""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from contact_friction_drive import build, predict
from evaluate_first_touch_pulses import readout
from evaluate_full_impulse_balance import step_data


GAP = "second_gap_rate_mm_s"
FORCE = "first_point_force_mN"
HELD = {"quarter_pos": .005, "quarter_neg": -.005, "three_quarter_pos": .015,
        "three_quarter_neg": -.015}


def load(path):
    return json.loads(path.read_bytes())


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def record(path, amplitude, calibration):
    trial = load(path)
    row = trial["readings"][1]
    if (not np.isclose(trial["amplitude"], amplitude, rtol=0, atol=1e-12)
            or not trial["trial"]["match"]["valid"] or row["force_N"][0] > .01
            or row["first_point_force_N"] <= .01):
        raise ValueError(f"Invalid pulse amplitude or contact mode in {path}")
    g = calibration["impulse_system"]["generalized"]
    m = np.array(g["robot_mass"])
    object_j = np.array(g["object_rows"][1]) @ np.array(g["object_mobility"])
    robot_j = np.array(g["robot_rows"][1]) @ np.linalg.inv(m)
    b, p = step_data(calibration, g), step_data(trial, g)
    if not np.array_equal(p["target"], b["target"]):
        raise ValueError(f"Joint target changed during {path}")
    object_terms = {k: float(1000*object_j@(v-b["object_contact"][k]))
                    for k, v in p["object_contact"].items()}
    drive = trial["dt"]*np.r_[np.zeros(6), p["projected"]-b["projected"]]
    robot = (p["input"]-b["input"] + drive
             + sum(v-b["robot_contact"][k] for k, v in p["robot_contact"].items()))
    robot_term = float(1000*robot_j@robot)
    now, before = readout(trial), readout(calibration)
    actual = {metric: now[metric]-before[metric] for metric in (GAP, FORCE)}
    return dict(amplitude_Nm=amplitude, **actual, robot_gap_mm_s=robot_term,
                object_gap_mm_s=sum(object_terms.values()), object_terms_mm_s=object_terms,
                balance_residual_mm_s=actual[GAP]-robot_term-sum(object_terms.values()))


def symmetric(pair):
    fields = (GAP, FORCE, "robot_gap_mm_s", "object_gap_mm_s", "balance_residual_mm_s")
    even = {key: (pair[0][key]+pair[1][key])/2 for key in fields}
    odd = {key: (pair[0][key]-pair[1][key])/2 for key in fields}
    for key in pair[0]["object_terms_mm_s"]:
        a, b = (p["object_terms_mm_s"][key] for p in pair)
        even[key], odd[key] = (a+b)/2, (a-b)/2
    return dict(even=even, odd=odd)


def freeze(folder, baseline, capture):
    calibration_path = baseline/"null_a"/"pulse.json"
    calibration = load(calibration_path)
    sources = [calibration_path, capture, Path(__file__), Path("contact_friction_drive.py"),
               Path("contact_impulse_step.py"), Path("probe_first_touch_pulses.py"),
               Path("research/滚转半幅复验协议_2026-11-12.md")]
    paths = {f"half_{side}_{repeat}": sign*.01
             for side, sign in (("pos", 1), ("neg", -1)) for repeat in ("a", "b")}
    half = {k: record(folder/k/"pulse.json", a, calibration) for k, a in paths.items()}
    sources.extend(folder/k/"pulse.json" for k in paths)
    null_path = folder/"null_check"/"pulse.json"
    null = record(null_path, 0., calibration)
    sources.append(null_path)
    if max(abs(null[GAP]), abs(null[FORCE])) > 1e-4:
        raise ValueError("Zero-input replay differs")
    groups = [symmetric([half[f"half_pos_{r}"], half[f"half_neg_{r}"]]) for r in ("a", "b")]
    even = np.mean([r["even"]["object_gap_mm_s"] for r in groups])
    coeff = float(even/.01**2)
    model = build(calibration, True, full_drive=True)
    zero = predict(model, [0., 0.])
    doses = {**HELD, "full_pos": .020, "full_neg": -.020}
    predictions = {}
    for key, a in doses.items():
        state = predict(model, [a, 0.])
        raw = float(1000*(state["velocity_m_s"][1]-zero["velocity_m_s"][1]))
        predictions[key] = dict(amplitude_Nm=a, raw_gap_mm_s=raw,
                                corrected_gap_mm_s=raw+coeff*a*a,
                                first_force_mN=1000*(state["force_N"][0]-zero["force_N"][0]))
    full_paths = [baseline/f"roll_{side}"/"pulse.json" for side in ("pos", "neg")]
    full = [record(p, a, calibration) for p, a in zip(full_paths, (.02, -.02), strict=True)]
    repeat_delta = {metric: max(abs(half[f"half_{s}_a"][metric]-half[f"half_{s}_b"][metric])
                                for s in ("pos", "neg")) for metric in (GAP, FORCE)}
    return dict(source_sha256={p.as_posix(): digest(p) for p in sources},
                object_quadratic_mm_s_per_Nm2=coeff, half=half, half_repeat_delta=repeat_delta,
                half_decomposition=groups, archived_full=full, full_decomposition=symmetric(full),
                predictions=predictions)


def score(folder, baseline, frozen):
    for path, sha in frozen["source_sha256"].items():
        if digest(Path(path)) != sha:
            raise ValueError(f"Frozen source changed: {path}")
    calibration = load(baseline/"null_a"/"pulse.json")
    measured = {key: record(folder/key/"pulse.json", a, calibration) for key, a in HELD.items()}
    pairs = {}
    for prefix in ("quarter", "three_quarter"):
        keys = (prefix+"_pos", prefix+"_neg")
        predicted = [frozen["predictions"][key] for key in keys]
        actual = [measured[key] for key in keys]
        outcomes = {}
        for label, expected, observed, floor in (("raw_gap", "raw_gap_mm_s", GAP, .05),
                                                  ("corrected_gap", "corrected_gap_mm_s", GAP, .05),
                                                  ("first_force", "first_force_mN", FORCE, .01)):
            forecast = [r[expected] for r in predicted]
            values = [r[observed] for r in actual]
            resolution = max(floor, 3*frozen["half_repeat_delta"][observed])
            resolved = abs((values[0]-values[1])/2) > resolution and abs((forecast[0]-forecast[1])/2) > floor
            agreement = all(x*y > 0 for x, y in zip(forecast, values, strict=True))
            outcomes[label] = dict(predicted=forecast, actual=values, resolution=resolution,
                                   mae=float(np.mean(np.abs(np.subtract(forecast, values)))),
                                   status="unresolved" if not resolved else "pass" if agreement else "fail")
        pairs[prefix] = dict(outcomes=outcomes, decomposition=symmetric(actual))
    return dict(pass_gate=all(p["outcomes"][k]["status"] == "pass" for p in pairs.values()
                              for k in ("corrected_gap", "first_force")),
                pairs=pairs, measured=measured)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("command", choices=("freeze", "score"))
    parser.add_argument("folder", type=Path)
    parser.add_argument("baseline", type=Path)
    parser.add_argument("capture", type=Path)
    args = parser.parse_args()
    folder = args.folder
    if args.command == "freeze":
        result = freeze(folder, args.baseline, args.capture)
        output = folder/"frozen.json"
        print(result["half_repeat_delta"], result["object_quadratic_mm_s_per_Nm2"])
    else:
        result = score(folder, args.baseline, load(folder/"frozen.json"))
        output = folder/"scores.json"
        print(json.dumps(result["pairs"], indent=2))
    with output.open("x", encoding="utf-8") as stream:
        json.dump(result, stream, indent=2)
