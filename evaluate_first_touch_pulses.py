"""Score one-step pulse pairs against the frozen first-contact derivatives."""

import argparse
import json
from pathlib import Path


CHANNELS = {"roll": (1, "N m"), "lateral": (4, "N")}
READOUTS = ("second_gap_rate_mm_s", "first_point_force_mN", "first_total_force_mN")


def readout(case):
    before, after = case["readings"][:2]
    return dict(
        second_gap_rate_mm_s=1000*(after["probes"][1]["gap_rate_m_s"] -
                                   before["probes"][1]["gap_rate_m_s"]),
        first_point_force_mN=1000*(after["first_point_force_N"]-before["first_point_force_N"]),
        first_total_force_mN=1000*(after["force_N"][1]-before["force_N"][1]),
    )


def score(folder):
    names = ("null_a", "null_b", "roll_pos", "roll_neg", "lateral_pos", "lateral_neg")
    cases = {name: json.loads((folder / name / "pulse.json").read_bytes()) for name in names}
    valid = {}
    for name, case in cases.items():
        if case["case"] != name:
            raise ValueError(f"Case mismatch in {name}")
        step = case["readings"][1]
        fixed, moving = step["force_N"]
        valid[name] = bool(case["trial"]["match"]["valid"] and fixed <= .01 and moving > .01
                           and step["matched_first_points"] > 0 and step["first_point_force_N"] > .01)
    zero_a, zero_b = readout(cases["null_a"]), readout(cases["null_b"])
    zero = {key: (zero_a[key]+zero_b[key])/2 for key in READOUTS}
    results = {}
    for name, (index, units) in CHANNELS.items():
        positive, negative = cases[name+"_pos"], cases[name+"_neg"]
        coefficients = positive["model"]["regimes"]["floating"]
        expected = dict(
            second_gap_rate_mm_s=1000*coefficients["second_gap_accel_per_input"][index]
                                * positive["amplitude"]*positive["dt"],
            first_point_force_mN=1000*coefficients["first_force_per_input"][index]*positive["amplitude"],
        )
        expected["first_total_force_mN"] = expected["first_point_force_mN"]
        pos, neg = readout(positive), readout(negative)
        metrics = {}
        for key in READOUTS:
            plus, minus = pos[key]-zero[key], neg[key]-zero[key]
            odd = (plus-minus)/2
            floor = .05 if key == "second_gap_rate_mm_s" else .01
            resolution = max(floor, 3*abs(zero_a[key]-zero_b[key]))
            direction = plus*expected[key] > 0 and minus*expected[key] < 0
            status = ("unresolved" if abs(odd) <= resolution or abs(expected[key]) <= floor
                      else "pass" if direction else "opposite_or_asymmetric")
            metrics[key] = dict(predicted_positive=expected[key], positive=plus, negative=minus,
                                odd=odd, resolution=resolution, sign_pair_agrees=direction, status=status)
        results[name] = dict(positive_amplitude=positive["amplitude"], input_units=units, metrics=metrics,
                             paired_zero_corrected_first_step=True)
    gate = all(valid.values()) and all(
        item["metrics"][key]["status"] == "pass" for item in results.values()
        for key in ("second_gap_rate_mm_s", "first_point_force_mN"))
    return dict(pass_gate=gate, valid_modes=valid, null_readouts=[zero_a, zero_b], channels=results)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("folder", type=Path)
    args = parser.parse_args()
    result = score(args.folder)
    with (args.folder / "scores.json").open("x", encoding="utf-8") as stream:
        json.dump(result, stream, indent=2)
    print(json.dumps(result, indent=2))
