"""Compare first-load activation against signed gap and causal gap transport."""

import argparse
import json
from pathlib import Path

import numpy as np

from audit_recontact_tangents import JAW_FRICTION, friction_solver
from predict_recontact_implicit import BRANCHES, contact_geometry, predict, read


def witness(row):
    return min(row["manifold"]["moving"], key=lambda point: point["separation_m"])


def run(folder, source):
    frozen = read(folder/"tangent_audit.json")
    solve = friction_solver(JAW_FRICTION, max_iterations=100000)
    cases = []
    for row in frozen["cases"]:
        if row["anchor"] != "establish":
            continue
        group, setting, frame = (row[key] for key in ("group", "setting", "frame"))
        case = read(folder/setting/f"{group}_establish.json")
        archive = read(source/"replays"/setting/f"{group}_{case['load_N']:+.3f}.json")
        timeline = archive["trial"]["rows"]
        window = timeline[frame-3:frame+1]
        if [f["k"] for f in window] != list(range(frame-2, frame+2)) or any(f["aborted"] for f in window):
            raise RuntimeError("Missing activation window")
        before, pre, onset, after = window
        same_witness = all(np.dot(witness(a)["normal_w"], witness(b)["normal_w"]) > .999
                           and np.linalg.norm(np.subtract(witness(a)["point_m"], witness(b)["point_m"])) < .0003
                           for a, b in zip(window[:-1], window[1:], strict=True))
        if not same_witness:
            raise RuntimeError(f"Changing nearest witness: {setting}/{group}")
        previous_gap, current_gap = (witness(f)["separation_m"] for f in (before, pre))
        transport = min(0., current_gap-previous_gap)
        predictions = {}
        for branch in BRANCHES:
            inputs = {k: case[branch][k] for k in ("pre", "model", "target", "base_wrench_world",
                                                  "payload_force_world")}
            geom = contact_geometry(pre["manifold"], inputs["pre"], inputs["model"], tangent=True)
            gap = geom[2]
            # Frozen comparator plus two gap-bias checks with the same solver.
            # The transport check uses the previous two geometries only.
            variants = dict(frozen=gap[0], transported=max(0., gap[0]+transport), zero_gap=0.)
            predictions[branch] = {}
            for model, moving_gap in variants.items():
                adjusted = gap.copy()
                adjusted[0] = moving_gap
                trial = predict(inputs, (*geom[:2], adjusted, *geom[3:]), case["dt"],
                                True, branch == "drive_off", solve)
                predictions[branch][model] = trial
                if model == "frozen" and not np.allclose(
                        trial["force_N"], row["forecasts"][branch]["support_and_jaws_2d"]["force_N"],
                        atol=1e-10, rtol=0.):
                    raise RuntimeError("Frozen 2-D prediction changed")
        cases.append(dict(group=group, setting=setting, anchor="establish", frame=frame,
            measured=row["measured"], forecasts=predictions,
            geometry=[dict(frame=f["k"], gap_m=witness(f)["separation_m"],
                           normal_speed_m_s=witness(f)["relative_normal_velocity_m_s"],
                           moving_force_N=f["force_N"][1],
                           witness_force_N=witness(f)["normal_force_N"]) for f in window],
            prior_gap_transport_m=transport))
    if len(cases) != 12:
        raise RuntimeError("Expected 12 first-load pairs")
    summary = {}
    measured = np.array([[r["measured"][b]["force_N"] for b in BRANCHES] for r in cases])
    for model in ("frozen", "transported", "zero_gap"):
        p = np.array([[r["forecasts"][b][model]["force_N"] for b in BRANCHES] for r in cases])
        nominal = np.all(p[:, 0] > .01, axis=1)
        off = p[:, 1, 1] <= .01
        summary[model] = dict(nominal_bilateral=int(nominal.sum()), drive_off_unloaded=int(off.sum()),
                              pair_correct=int((nominal & off).sum()),
                              force_mae_N=np.abs(p-measured).mean(axis=0).tolist())
    return dict(summary=summary, cases=cases)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    for name in ("folder", "source", "out"):
        parser.add_argument(name, type=Path)
    args = parser.parse_args()
    result = run(args.folder, args.source)
    with args.out.open("x", encoding="utf-8") as stream:
        json.dump(result, stream, indent=2)
    print(json.dumps(result["summary"], indent=2))
