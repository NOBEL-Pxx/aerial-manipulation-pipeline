"""Validate the supported impulse model on the archived matched pulses."""

import argparse
import json
from pathlib import Path

import numpy as np

from contact_impulse_step import predict
from evaluate_first_touch_pulses import readout


PAIRS = {"roll": (0, .020), "lateral": (1, .150)}
METRICS = {"second_gap_rate_mm_s": .05, "first_point_force_mN": .01}


def evaluate(calibration, pulses):
    system = calibration["impulse_system"]
    dt = calibration["dt"]
    inputs = (system, system["null_velocity_m_s"], system["null_force_N"], dt)
    reference = predict(*inputs, [0., 0.])
    if not np.allclose(reference["force_N"], system["null_force_N"], atol=1e-7):
        raise RuntimeError("Zero-input solution failed to reproduce the measured contact impulse")
    # Demonstrate that an opening free velocity releases the contact rather
    # than producing a tensile normal force.
    detached = dict(system, velocity_per_wrench_impulse=
                    [[1., 0.]] + [[0., 0.]]*(len(system["witnesses"])-1))
    release = predict(detached, *inputs[1:], [.1/dt, 0.])
    if release["active"][0] or release["force_N"][0] != 0.:
        raise RuntimeError("Opening contact should release")
    return dict(synthetic_release=release, **score_predictions(
        calibration, pulses, lambda dose: predict(*inputs, dose)))


def score_predictions(calibration, pulses, predict_dose):
    reference = predict_dose([0., 0.])

    def load(name):
        return json.loads((pulses / name / "pulse.json").read_bytes())

    null_cases = [load("null_a"), load("null_b")]
    nulls = [readout(case) for case in null_cases]
    null = {k: np.mean([r[k] for r in nulls]) for k in METRICS}
    if not all(np.isclose(readout(calibration)[k], null[k], rtol=0., atol=1e-4) for k in METRICS):
        raise RuntimeError("Calibration null differs from the archived matched nulls")
    results = {}
    for channel, (index, amplitude) in PAIRS.items():
        predictions, measured = [], []
        for suffix, sign in (("pos", 1), ("neg", -1)):
            dose = np.zeros(2)
            dose[index] = sign*amplitude
            prediction = predict_dose(dose)
            case = load(f"{channel}_{suffix}")
            row = case["readings"][1]
            valid = (case["trial"]["match"]["valid"] and row["force_N"][0] <= .01
                     and row["first_point_force_N"] > .01)
            if not valid:
                raise RuntimeError(f"Pulse no longer satisfies the registered match: {channel} {suffix}")
            measured.append(readout(case))
            predictions.append(prediction)
        comparison = {}
        for metric, floor in METRICS.items():
            field, slot = (("velocity_m_s", 1) if metric.startswith("second")
                           else ("force_N", 0))
            forecast = [1000*(p[field][slot]-reference[field][slot]) for p in predictions]
            actual = [row[metric]-null[metric] for row in measured]
            resolution = max(floor, 3*abs(nulls[0][metric]-nulls[1][metric]))
            odd = (actual[0]-actual[1])/2
            agreement = all(a*b > 0 for a, b in zip(forecast, actual, strict=True))
            resolved = abs(odd) > resolution and abs((forecast[0]-forecast[1])/2) > floor
            comparison[metric] = dict(predicted=forecast, observed=actual, observed_odd=odd,
                                      resolution=resolution, agrees=agreement,
                                      status="unresolved" if not resolved else
                                      "pass" if agreement else "direction_mismatch")
        results[channel] = dict(comparison=comparison, prediction=predictions)
    gate = all(r["status"] == "pass" for group in results.values()
               for r in group["comparison"].values())
    return dict(pass_gate=gate, baseline=reference, channels=results)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("calibration", type=Path)
    parser.add_argument("pulses", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    results = evaluate(json.loads(args.calibration.read_bytes()), args.pulses)
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(results, stream, indent=2)
    print("PASS" if results["pass_gate"] else "FAIL")
    for channel, group in results["channels"].items():
        for name, metrics in group["comparison"].items():
            print(channel, name, metrics)
