"""Audit the separating speed and compare frozen 1-D and 2-D friction models."""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from predict_recontact_implicit import BRANCHES, SETTINGS, SUPPORT_FRICTION, contact_geometry, predict, read


JAW_FRICTION = .65  # same effective value as the support comparison, without fitting labels


def project(vector, radius):
    return vector*min(1., radius/max(np.linalg.norm(vector), 1e-30))


def friction_solver(jaw_mu, max_iterations=20000):
    def solve(geometry, effective, mobility, normal_w, free_robot, free_object, free_gap):
        jr, jo, _, tr, to = geometry
        count = len(jr)
        r = np.vstack((jr, tr))
        o = np.vstack((jo, to))
        response = np.linalg.solve(effective, r.T)
        w = r@response+o@mobility@o.T
        w[:count, :count] = normal_w
        w[count:, count:] += np.eye(2*count)*max(np.diag(w))*1e-7
        free = np.r_[free_gap, tr@free_robot+to@free_object]
        impulse = np.zeros(len(w))
        velocity = free.copy()
        mu = np.r_[[jaw_mu]*2, [SUPPORT_FRICTION]*(count-2)]
        blocks = [slice(count+2*i, count+2*i+2) for i in range(count)]
        tangent_steps = [1./np.linalg.eigvalsh(w[b, b])[-1] for b in blocks]
        error = float("inf")
        for iteration in range(max_iterations):
            for i, (block, step) in enumerate(zip(blocks, tangent_steps, strict=True)):
                new_normal = max(0., impulse[i]-velocity[i]/w[i, i])
                velocity += w[:, i]*(new_normal-impulse[i])
                impulse[i] = new_normal
                new_tangent = project(impulse[block]-step*velocity[block], mu[i]*new_normal)
                velocity += w[:, block]@(new_tangent-impulse[block])
                impulse[block] = new_tangent
            if iteration % 20 == 0:
                velocity = free+w@impulse
                normal_error = np.max(np.abs(np.maximum(
                    0., impulse[:count]-velocity[:count]/np.diag(w)[:count])-impulse[:count]))
                tangent_error = max(np.linalg.norm(project(impulse[b]-s*velocity[b], mu[i]*impulse[i])
                                                   -impulse[b])
                                    for i, (b, s) in enumerate(zip(blocks, tangent_steps, strict=True)))
                error = max(normal_error, tangent_error)
                if error < 1e-9:
                    break
        if error >= 1e-9:
            raise RuntimeError(f"2-D Coulomb projected impulse residual {error:.3g} N s")
        normal = impulse[:count]
        tangents = impulse[count:]
        return (normal, velocity[:count], w[:count, count:]@tangents,
                response[:, count:]@tangents,
                dict(tangential_impulse_Ns=tangents.reshape(-1, 2).tolist(),
                     solver_iterations=iteration+1, projected_residual_Ns=float(error)))
    return solve


def run(folder, source):
    sha = hashlib.sha256((source/"scores.json").read_bytes()).hexdigest()
    previous = read(folder/"implicit_prediction.json")
    old = {(r["group"], r["setting"], r["anchor"]): r for r in previous["cases"]}
    solvers = {"support_1d": None, "support_2d": friction_solver(0.),
               "support_and_jaws_2d": friction_solver(JAW_FRICTION)}
    rows = []
    for setting in SETTINGS:
        if read(folder/setting/"manifest.json")["scores_sha256"] != sha:
            raise RuntimeError(f"Manifest changed: {setting}")
        for path in sorted((folder/setting).glob("test_*.json")):
            case = read(path)
            group, anchor = case["group"], case["anchor"]
            record = source/"replays"/setting/f"{group}_{case['load_N']:+.3f}.json"
            for p in (path, record):
                if hashlib.sha256(p.read_bytes()).hexdigest() != previous["input_sha256"][str(p)]:
                    raise RuntimeError(f"Frozen input changed: {p}")
            pre = read(record)["trial"]["rows"][case["frame"]-2]
            if pre["k"] != case["frame"]-1 or pre["aborted"]:
                raise RuntimeError("Missing preceding frame")
            forecasts = {}
            for branch in BRANCHES:
                inputs = {k: case[branch][k] for k in ("pre", "model", "target",
                                                       "base_wrench_world", "payload_force_world")}
                geom = contact_geometry(pre["manifold"], inputs["pre"], inputs["model"], tangent=True)
                witness = min(pre["manifold"]["moving"], key=lambda p: p["separation_m"])
                forecasts[branch] = {name: predict(inputs, geom, case["dt"], True, branch == "drive_off", solver)
                                     for name, solver in solvers.items()}
                baseline = forecasts[branch]["support_1d"]
                if not np.allclose(baseline["force_N"],
                       old[group, setting, anchor]["forecasts"][branch]["implicit_drive"]["force_N"],
                       atol=1e-10, rtol=0.):
                    raise RuntimeError("The 1-D baseline changed")
                terms = baseline["free_gap_terms_m_s"]
                pre_speed = terms["pre_robot"][1]+terms["pre_object"][1]
                if abs(pre_speed-witness["relative_normal_velocity_m_s"]) > 1e-5:
                    raise RuntimeError(f"Geometric relative speed mismatch: {group} {setting} {anchor}")
            measured = old[group, setting, anchor]["measured"]
            rows.append(dict(group=group, setting=setting, anchor=anchor, frame=case["frame"],
                             measured=measured, forecasts=forecasts))
    if len(rows) != 24:
        raise RuntimeError(f"Expected 24 frozen pairs, got {len(rows)}")
    summary = {}
    for model in solvers:
        summary[model] = {}
        for anchor in ("establish", "sustained"):
            batch = [r for r in rows if r["anchor"] == anchor]
            p = np.array([[r["forecasts"][b][model]["force_N"] for b in BRANCHES] for r in batch])
            y = np.array([[r["measured"][b]["force_N"] for b in BRANCHES] for r in batch])
            both = np.all(p[:, 0] > .01, axis=1)
            unloaded = p[:, 1, 1] <= .01
            summary[model][anchor] = dict(n=len(batch), nominal_bilateral=int(both.sum()),
                drive_off_unloaded=int(unloaded.sum()), pair_correct=int((both & unloaded).sum()),
                nominal_50_200mN=int(np.all((p[:, 0] >= .05) & (p[:, 0] <= .20), axis=1).sum()),
                force_mae_N=np.abs(p-y).mean(axis=0).tolist())
    return dict(summary=summary, cases=rows, source_sha256=sha,
                coefficients=dict(support=SUPPORT_FRICTION, jaws=JAW_FRICTION))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    for name in ("folder", "source", "out"):
        parser.add_argument(name, type=Path)
    args = parser.parse_args()
    result = run(args.folder, args.source)
    with args.out.open("x", encoding="utf-8") as stream:
        json.dump(result, stream, indent=2)
    print(json.dumps(result["summary"], indent=2))
