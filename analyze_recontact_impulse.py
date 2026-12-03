"""Close the measured object and robot one-step impulse accounts."""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from compare_contact_boundary_models import SETTINGS, read
from contact_local_dynamics import skew


CONTACTS = ("moving", "fixed", "support")


def contact_impulses(record, dt):
    pre, model = record["pre"], record["model"]
    jac = np.asarray(model["jacobian"])
    centers = np.asarray(pre["finger_com"])
    center = np.asarray(pre["object"][:3])
    robot, payload, net = {}, {}, {}
    for index, name in enumerate(CONTACTS):
        normal = [(r["point_m"], dt*r["normal_force_N"]*np.asarray(r["normal_w"]))
                  for r in record["normal"][name]]
        friction = [(r["point_m"], np.asarray(r["impulse_Ns"])) for r in record["friction"][name]]
        for kind, samples in (("normal", normal), ("tangent", friction)):
            key = f"{name}_{kind}"
            j_robot = np.zeros(jac.shape[-1])
            j_payload = np.zeros(6)
            j_world = np.zeros(3)
            for point, impulse in samples:
                point = np.asarray(point)
                j_world += impulse
                if name != "support":
                    body_jac = jac[index+1]
                    point_jac = body_jac[:3]-skew(point-centers[index])@body_jac[3:]
                    j_robot += point_jac.T@impulse
                    impulse = -impulse
                j_payload += np.r_[impulse, np.cross(point-center, impulse)]
            robot[key], payload[key], net[key] = j_robot, j_payload, j_world
    return robot, payload, net


def velocity(state):
    return np.r_[state["root"][7:], state["qd"]]


def balance(record, dt, drive_off):
    pre, post, model = record["pre"], record["post"], record["model"]
    mass = np.asarray(model["mass"])
    n = len(mass)-len(pre["qd"])
    grip = model["ids"][5]
    robot, payload, net = contact_impulses(record, dt)
    external = np.asarray(record["payload_force_world"])
    weight = np.array([0., 0., -9.81*model["object_mass"]])
    payload["applied_load"] = dt*np.r_[external, np.zeros(3)]
    payload["gravity"] = dt*np.r_[weight, np.zeros(3)]
    po, pn = (np.asarray(p["object"]) for p in (pre, post))
    i_body = np.asarray(model["object_inertia"])

    def angular(state):
        rotation = Rotation.from_quat(state[3:7]).as_matrix()
        return rotation@i_body@rotation.T@state[10:]

    object_linear = model["object_mass"]*(pn[7:10]-po[7:10])
    object_delta = np.r_[object_linear, angular(pn)-angular(po)
                         + np.cross(pn[:3]-po[:3], model["object_mass"]*pn[7:10])]
    object_residual = object_delta-sum(payload.values())
    j_base = np.asarray(model["jacobian"])[0]
    robot["base_wrench"] = dt*j_base.T@np.asarray(record["base_wrench_world"])
    robot["gravity"] = -dt*np.asarray(model["gravity_compensation"])
    robot["explicit_effort"] = dt*np.r_[np.zeros(n), record["actuation"]["explicit"]]
    if robot["gravity"].shape != (len(mass),):
        raise RuntimeError("Gravity API did not return full floating-base generalized force")
    robot_delta = mass@(velocity(post)-velocity(pre))
    inferred = robot_delta-sum(robot.values())
    target = np.asarray(post["q"]).copy()
    target[model["ids"]] = record["target"]
    k, d = np.array(model["stiffness"]), np.array(model["damping"])
    if drive_off:
        k[grip] = d[grip] = 0.
    limit = np.asarray(model["effort_limit"])
    pd = np.clip(k*(target-post["q"])-d*post["qd"], -limit, limit)
    robot["gripper_pd"] = np.zeros(len(mass))
    robot["gripper_pd"][n+grip] = dt*pd[grip]
    robot["other_joint_pd"] = dt*np.r_[np.zeros(n), pd]
    robot["other_joint_pd"][n+grip] = 0.
    robot_residual = robot_delta-sum(robot.values())
    gripper_row = np.linalg.solve(mass.T, np.eye(len(mass))[n+grip])
    as_lists = lambda terms: {k: v.tolist() for k, v in terms.items()}
    return dict(force_N=record["force_N"], dt=dt, payload_impulses=as_lists(payload),
                impulse_on_sensor_body_Ns=as_lists(net), payload_delta=object_delta.tolist(),
                payload_residual=object_residual.tolist(), robot_impulses=as_lists(robot),
                robot_delta=robot_delta.tolist(), robot_residual=robot_residual.tolist(),
                drive_plus_unmodeled=inferred.tolist(), grip_index=n+grip,
                gripper_post_pd_Nm=float(pd[grip]),
                gripper_projected_Nm=record["actuation"]["projected"][grip],
                gripper_inferred_drive_plus_unmodeled_Nm=float(inferred[n+grip]/dt),
                gripper_velocity_contributions_rad_s={k: float(gripper_row@v) for k, v in robot.items()},
                gripper_velocity_residual_rad_s=float(gripper_row@robot_residual),
                gripper_delta_velocity_rad_s=float(post["qd"][grip]-pre["qd"][grip]))


def analyze(folder, source):
    sha = hashlib.sha256((source/"scores.json").read_bytes()).hexdigest()
    collector = hashlib.sha256(Path("probe_recontact_impulse.py").read_bytes()).hexdigest()
    rows = []
    for setting in SETTINGS:
        metadata = read(folder/setting/"manifest.json")
        if (metadata["setting"], metadata["scores_sha256"], metadata["collector_sha256"]) != (setting, sha, collector):
            raise RuntimeError(f"Provenance mismatch: {setting}")
        for path in sorted((folder/setting).glob("test_*.json")):
            case = read(path)
            dt = case["dt"]
            result = {name: balance(case[name], dt, name == "drive_off") for name in ("nominal", "drive_off")}
            on, off = result["nominal"], result["drive_off"]
            n = len(on["robot_delta"])-len(case["nominal"]["pre"]["qd"])
            inferred_delta = (np.asarray(on["drive_plus_unmodeled"])[n:]
                              - np.asarray(off["drive_plus_unmodeled"])[n:])/dt
            projected_delta = (np.asarray(case["nominal"]["actuation"]["projected"])
                               - np.asarray(case["drive_off"]["actuation"]["projected"]))
            projected_residual = inferred_delta-projected_delta
            rows.append(dict(group=case["group"], setting=setting, anchor=case["anchor"],
                             frame=case["frame"], **result,
                             paired_joint_balance=dict(inferred_change_Nm=inferred_delta.tolist(),
                                 projected_change_Nm=projected_delta.tolist(),
                                 residual_Nm=projected_residual.tolist())))
    return dict(source_sha256=sha, cases=rows)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("folder", type=Path)
    parser.add_argument("source", type=Path)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    results = analyze(args.folder, args.source)
    with (args.output or args.folder/"balance.json").open("x", encoding="utf-8") as stream:
        json.dump(results, stream, indent=2)
    for case in results["cases"]:
        nominal, off = case["nominal"], case["drive_off"]
        print(case["setting"], case["group"], case["anchor"], case["frame"],
              "force_mN", np.round(1000*np.array(nominal["force_N"]), 2),
              "off_mN", np.round(1000*np.array(off["force_N"]), 2),
              "object_residual_mNs", np.round(1000*np.array(nominal["payload_residual"][:3]), 4),
              "drive_PD_inferred_Nm", np.round([nominal["gripper_post_pd_Nm"],
                    nominal["gripper_inferred_drive_plus_unmodeled_Nm"]], 6))
