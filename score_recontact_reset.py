"""Test a causal-in-time local recontact rollout against archived PhysX labels."""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from compare_contact_boundary_models import SETTINGS, read
from contact_impulse_step import solve_unilateral
from grip_compliance import GripCompliance
from validate_contact_transitions import force_clocks
from validate_moving_transition_prospective import HORIZON
from validate_fixed_arrival import event_times


def rollout(snapshot, load, dt, steps, support_seed=True):
    system = snapshot["system"]
    g = system["generalized"]
    jr, jo = np.asarray(g["robot_rows"]), np.asarray(g["object_rows"])
    effective, mo = np.array(g["robot_mass"]), np.asarray(g["object_mobility"])
    k, d = np.asarray(snapshot["stiffness"]), np.asarray(snapshot["damping"])
    offset = len(effective)-len(k)
    effective[offset:, offset:] += np.diag(dt*d+dt**2*k)
    mr = np.linalg.inv(effective)
    w = jr@mr@jr.T + jo@mo@jo.T
    w += np.eye(len(w))*np.max(np.diag(w))*1e-7
    v, vo = np.asarray(snapshot["robot_velocity"]), np.asarray(snapshot["object_velocity"])
    q, target = np.array(snapshot["joint_pos"]), np.array(snapshot["joint_target"])
    gap = np.array([p["separation_m"] for p in system["witnesses"]])
    axis = np.asarray(snapshot["load_axis"])
    tangent_axis = np.r_[axis, np.zeros(3)]
    tangent_mobility = tangent_axis@mo@tangent_axis
    coupling = jo@mo@tangent_axis
    external = np.r_[load*axis + [0., 0., -9.81/mo[0,0]], np.zeros(3)]
    grip = snapshot["gripper_index"]
    guard = GripCompliance((-.1, .9), dt=dt, max_deflection=.09)
    guard.enabled = True
    guard.target = target[grip]
    result = []
    for step in range(steps):
        if step:
            target[grip] = guard.update(-.1, q[grip], result[-1])
        impulse = np.zeros_like(v)
        impulse[offset:] = dt*(k*(target-q)-d*v[offset:])
        free_v, free_o = v+mr@impulse, vo+dt*mo@external
        speed = jr@free_v + jo@free_o + gap/dt
        tangent = 0.
        for _ in range(8):
            normal, _ = solve_unilateral(w, speed+coupling*tangent)
            support = snapshot["support_force_N"]*dt if step == 0 and support_seed else normal[2:].sum()
            limit = .65*support
            tangent = float(np.clip(-(tangent_axis@free_o+coupling@normal)/tangent_mobility,
                                    -limit, limit))
        normal, _ = solve_unilateral(w, speed+coupling*tangent)
        v = free_v + mr@jr.T@normal
        vo = free_o + mo@(jo.T@normal+tangent_axis*tangent)
        q += dt*v[offset:]
        gap = np.maximum(0., gap+dt*(jr@v+jo@vo))
        result.append(normal[[1, 0]]/dt)
    return np.asarray(result).reshape(-1, 2)


def forecast(snapshot, original, dose, dt, support_seed):
    trace = np.array(original)
    if not snapshot or "unavailable" in snapshot or snapshot["frame"] == HORIZON:
        return trace, None
    start = snapshot["frame"]
    local = rollout(snapshot, dose, dt, HORIZON-start, support_seed)
    if not np.isfinite(local).all():
        raise RuntimeError("Nonfinite local forecast")
    trace[start:] = local
    return trace, dict(first_forecast_frame=start+1, support_N=snapshot["support_force_N"],
                       gap_m=[p["separation_m"] for p in snapshot["system"]["witnesses"][:2]],
                       relative_speed_m_s=[p["relative_normal_velocity_m_s"]
                                           for p in snapshot["system"]["witnesses"][:2]])


def score(source, folder):
    scores = source/"scores.json"
    sha = hashlib.sha256(scores.read_bytes()).hexdigest()
    collector_sha = hashlib.sha256(Path("collect_recontact_state.py").read_bytes()).hexdigest()
    for setting in SETTINGS:
        manifest = read(folder/setting/"manifest.json")
        if (manifest["setting"], manifest["scores_sha256"], manifest["collector_sha256"]) != (
                setting, sha, collector_sha):
            raise RuntimeError(f"Collection provenance mismatch: {setting}")
    previous = read(scores)
    critical_keys = {(r["group"], r["load_N"]) for r in previous["critical"]}
    names = ("baseline", "candidate", "local", "local_no_support_seed", "oracle_time_local")
    by_setting, details = {s: [] for s in SETTINGS}, []
    for row in previous["episodes"]:
        group, load = row["group"], row["load_N"]
        original = row["forecasts"]
        trigger = original["candidate"]["clocks"]["recontact"]
        entry = dict(group=group, load_N=load, actual=row["actual"], by_setting={})
        for setting in SETTINGS:
            measured = row["physx_N"][setting]
            snapshots = {}
            dt = 1/60
            if trigger is not None:
                replay = read(folder/setting/f"{group}_{load:+.3f}.json")
                if (replay["trigger"] != trigger or replay["aborted"] or not replay["match"]["valid"]
                        or len(replay["forces_N"]) != HORIZON
                        or force_clocks(replay["forces_N"], HORIZON) != force_clocks(measured, HORIZON)):
                    raise RuntimeError(f"Recontact replay mismatch: {setting}/{group}/{load:+.3f}")
                snapshots = replay["snapshots"]
                measured = replay["forces_N"]
            traces = {name: np.asarray(value["force_N"]) for name, value in original.items()}
            inputs = {}
            for name, snapshot, support in (("local", "predicted", True),
                                             ("local_no_support_seed", "predicted", False),
                                             ("oracle_time_local", "oracle", True)):
                traces[name], inputs[name] = forecast(snapshots.get(snapshot), traces["candidate"],
                                                      load, dt, support)
            forecasts = {name: dict(clocks=event_times(trace), force_N=trace.tolist())
                         for name, trace in traces.items()}
            errors = {}
            local = inputs["local"]
            if local:
                start = local["first_forecast_frame"]-1
                errors = {name: np.abs(trace[start:]-np.asarray(measured)[start:]).mean(axis=0).tolist()
                          for name, trace in traces.items()}
            result = dict(group=group, load_N=load, actual=row["actual"], forecasts=forecasts,
                          measured_N=measured, inputs=inputs, post_reset_mae_N=errors)
            by_setting[setting].append(result)
            entry["by_setting"][setting] = result
        details.append(entry)
    summary = {}
    for setting, rows in by_setting.items():
        valid = [r for r in rows if r["actual"]["capture"]["truth"] is not None]
        results = {}
        for sign in (-1, 1):
            subset = [r for r in valid if r["load_N"]*sign > 0]
            metrics = {}
            for name in names:
                counts = dict(tp=0, tn=0, fp=0, fn=0, critical=0)
                for row in subset:
                    label = row["actual"]["capture"]["truth"]
                    hit = row["forecasts"][name]["clocks"]["capture"] is not None
                    counts["tp" if label and hit else "fn" if label else "fp" if hit else "tn"] += 1
                    counts["critical"] += hit and (row["group"], row["load_N"]) in critical_keys
                metrics[name] = counts
            results[str(sign)] = metrics
        summary[setting] = results
    return dict(source_sha256=sha, summary=summary, critical=previous["critical"], episodes=details)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("source", type=Path)
    parser.add_argument("folder", type=Path)
    args = parser.parse_args()
    result = score(args.source, args.folder)
    with (args.folder/"scores.json").open("x", encoding="utf-8") as stream:
        json.dump(result, stream, indent=2)
    print(json.dumps(result["summary"], indent=2))
