"""Predict paired one-step recontact forces from pre-step state and commands."""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from compare_contact_boundary_models import SETTINGS, read
from contact_impulse_step import solve_unilateral
from contact_local_dynamics import skew


BRANCHES = ("nominal", "drive_off")
MODELS = ("explicit_drive", "implicit_drive")
CONTACT_N = .01
SUSTAINED_BAND_N = (.05, .20)
POST_HALF_WIDTH_M = .01
POST_TOP_M = 1.
POST_CENTER_XY_M = np.array([0., 2.])
PAYLOAD_HALF_WIDTH_M = .015
SUPPORT_FRICTION = .65  # same effective 1-D support coefficient as the earlier rollout


def support_geometry(pre):
    center = np.asarray(pre["object"][:3])
    rotation = Rotation.from_quat(pre["object"][3:7]).as_matrix()
    normal = rotation[:, 2]
    bottom = center-PAYLOAD_HALF_WIDTH_M*normal
    for sx in (-1, 1):
        for sy in (-1, 1):
            xy = POST_CENTER_XY_M+POST_HALF_WIDTH_M*np.array([sx, sy])
            point = np.r_[xy, POST_TOP_M]
            yield point, normal, float(normal@(bottom-point))


def contact_geometry(previous, pre, model, tangent=False):
    # Discard the measured force fields before constructing solver inputs.
    geometry = {}
    for name, records in previous.items():
        witness = min(records, key=lambda p: p["separation_m"])
        geometry[name] = tuple(witness[key] for key in ("point_m", "normal_w", "separation_m"))
    robot_rows, object_rows, gaps = [], [], []
    tangent_robot, tangent_object = [], []
    center = np.asarray(pre["object"][:3])

    def add(normal, gap, robot_map, object_map):
        robot_rows.append(normal@robot_map)
        object_rows.append(normal@object_map)
        gaps.append(gap)
        if tangent:
            seed = np.eye(3)[np.argmin(np.abs(normal))]
            t1 = np.cross(normal, seed)
            t1 /= np.linalg.norm(t1)
            directions = np.stack((t1, np.cross(normal, t1)))
            tangent_robot.extend(directions@robot_map)
            tangent_object.extend(directions@object_map)

    for index, name in enumerate(("moving", "fixed")):
        point, normal, gap = geometry[name]
        point, normal = np.asarray(point), np.asarray(normal)
        jac = np.asarray(model["jacobian"][index+1])
        add(normal, gap, jac[:3]-skew(point-pre["finger_com"][index])@jac[3:],
            -np.column_stack((np.eye(3), -skew(point-center))))
    for point, normal, gap in support_geometry(pre):
        add(normal, gap, np.zeros((3, len(robot_rows[0]))),
            np.column_stack((np.eye(3), -skew(point-center))))
    normal_data = np.asarray(robot_rows), np.asarray(object_rows), np.asarray(gaps)
    if tangent:
        return *normal_data, np.asarray(tangent_robot), np.asarray(tangent_object)
    return normal_data


def predict(inputs, geometry, dt, implicit, drive_off, contact_solver=None):
    pre, model, target = (inputs[k] for k in ("pre", "model", "target"))
    jr, jo, gap = geometry[:3]
    mass = np.asarray(model["mass"])
    joint_velocity = np.asarray(pre["qd"])
    velocity = np.r_[pre["root"][7:], joint_velocity]
    object_velocity = np.asarray(pre["object"][7:])
    root_dofs = len(mass)-len(joint_velocity)
    grip = model["ids"][5]
    k, d = np.array(model["stiffness"]), np.array(model["damping"])
    if drive_off:
        k[grip] = d[grip] = 0.
    error = np.zeros_like(k)
    error[model["ids"]] = np.asarray(target)-np.asarray(pre["q"])[model["ids"]]
    gain = d+dt*k if implicit else np.zeros_like(d)
    command = k*error if implicit else k*error-d*joint_velocity
    gravity = np.asarray(model["gravity_compensation"])
    compensation = gravity[root_dofs:].copy()
    compensation[grip] = 0.  # v18 ArmSink command
    base_wrench = np.asarray(model["jacobian"][0]).T@inputs["base_wrench_world"]
    wrench = base_wrench-gravity
    wrench[root_dofs:] += compensation
    obj_mass = model["object_mass"]
    rot = Rotation.from_quat(pre["object"][3:7]).as_matrix()
    inertia = rot@np.asarray(model["object_inertia"])@rot.T
    mobility = np.zeros((6, 6))
    mobility[:3, :3] = np.eye(3)/obj_mass
    mobility[3:, 3:] = np.linalg.inv(inertia)
    object_force = np.r_[np.asarray(inputs["payload_force_world"])+[0., 0., -9.81*obj_mass],
                         np.zeros(3)]
    free_object = object_velocity+dt*mobility@object_force
    axis = np.asarray(inputs["payload_force_world"])
    tangent_axis = np.r_[axis/np.linalg.norm(axis), np.zeros(3)]
    tangent_mobility = tangent_axis@mobility@tangent_axis
    coupling = jo@mobility@tangent_axis
    limit = np.asarray(model["effort_limit"])
    clamped = np.zeros(len(k), dtype=bool)
    torque = np.zeros_like(k)
    for _ in range(len(k)+1):
        effective = mass.copy()
        effective[root_dofs:, root_dofs:] += dt*np.diag(np.where(clamped, 0., gain))
        drive = np.where(clamped, np.clip(torque, -limit, limit), command)
        rhs = mass@velocity+dt*wrench
        rhs[root_dofs:] += dt*drive
        free_robot = np.linalg.solve(effective, rhs)
        response = np.linalg.solve(effective, jr.T)
        w = jr@response+jo@mobility@jo.T
        w += np.eye(len(w))*max(np.diag(w))*1e-7
        free_gap_speed = jr@free_robot+jo@free_object+gap/dt
        if contact_solver is None:
            tangent = 0.
            for _ in range(32):
                normal, _ = solve_unilateral(w, free_gap_speed+coupling*tangent)
                maximum = SUPPORT_FRICTION*normal[2:].sum()
                new_tangent = float(np.clip(-(tangent_axis@free_object+coupling@normal)/tangent_mobility,
                                            -maximum, maximum))
                if abs(new_tangent-tangent) < 1e-10:
                    break
                tangent = new_tangent
            tangent_gap = coupling*tangent
            normal, slack = solve_unilateral(w, free_gap_speed+tangent_gap)
            robot_tangent_delta = np.zeros_like(free_robot)
            tangent_report = dict(support_tangent_Ns=tangent)
        else:
            normal, slack, tangent_gap, robot_tangent_delta, tangent_report = contact_solver(
                geometry, effective, mobility, w, free_robot, free_object, free_gap_speed)
        post_robot = free_robot+response@normal+robot_tangent_delta
        torque = command-gain*post_robot[root_dofs:]
        active = np.abs(torque) > limit
        if np.array_equal(active, clamped):
            torque = np.clip(torque, -limit, limit)
            break
        clamped = active
    else:
        raise RuntimeError("Drive saturation active set did not settle")
    pad = lambda joint: np.r_[np.zeros(root_dofs), joint]
    contributions = dict(
        pre_robot=jr@velocity, pre_object=jo@object_velocity, gap=gap/dt,
        implicit_mobility_change=jr@(np.linalg.solve(effective, mass@velocity)-velocity),
        base_wrench=dt*jr@np.linalg.solve(effective, base_wrench),
        robot_gravity=-dt*jr@np.linalg.solve(effective, gravity),
        joint_gravity_compensation=dt*jr@np.linalg.solve(effective, pad(compensation)),
        other_drive=dt*jr@np.linalg.solve(effective, pad(np.where(np.arange(len(k)) == grip, 0., drive))),
        grip_drive=dt*jr@np.linalg.solve(effective, pad(np.where(np.arange(len(k)) == grip, drive, 0.))),
        payload_load=dt*jo@mobility@np.r_[inputs["payload_force_world"], np.zeros(3)],
        payload_gravity=dt*jo@mobility@np.array([0., 0., -9.81*obj_mass, 0., 0., 0.]))
    if not np.allclose(sum(contributions.values()), free_gap_speed, atol=1e-10, rtol=0.):
        raise RuntimeError("Free gap velocity decomposition failed")
    return dict(force_N=(normal[[1, 0]]/dt).tolist(), torque_Nm=float(torque[grip]),
                gripper_velocity_rad_s=float(post_robot[root_dofs+grip]),
                gap_m=gap[[1, 0]].tolist(), free_gap_speed_m_s=free_gap_speed[[1, 0]].tolist(),
                normal_impulse_Ns=normal.tolist(),
                free_gap_terms_m_s={key: val[[1, 0]].tolist() for key, val in contributions.items()},
                tangent_gap_delta_m_s=tangent_gap[[1, 0]].tolist(),
                normal_gap_delta_m_s=(w@normal)[[1, 0]].tolist(),
                minimum_slack_m_s=float(np.min(slack)), **tangent_report)


def run(folder, source):
    data, files = [], {}
    for setting in SETTINGS:
        manifest = read(folder/setting/"manifest.json")
        if manifest["scores_sha256"] != hashlib.sha256((source/"scores.json").read_bytes()).hexdigest():
            raise RuntimeError("Source manifest changed")
        for path in sorted((folder/setting).glob("test_*.json")):
            case = read(path)
            record = source/"replays"/setting/f"{case['group']}_{case['load_N']:+.3f}.json"
            archived = read(record)
            previous = archived["trial"]["rows"][case["frame"]-2]
            if previous["k"] != case["frame"]-1 or previous["aborted"]:
                raise RuntimeError("Geometry is not from the pre-step frame")
            for p in (path, record):
                files[str(p)] = hashlib.sha256(p.read_bytes()).hexdigest()
            forecasts = {}
            for branch in BRANCHES:
                inputs = {k: case[branch][k] for k in ("pre", "model", "target", "base_wrench_world",
                                                       "payload_force_world")}
                geometry = contact_geometry(previous["manifold"], inputs["pre"], inputs["model"])
                forecasts[branch] = {name: predict(inputs, geometry, case["dt"],
                    name == "implicit_drive", branch == "drive_off") for name in MODELS}
            measured = {branch: dict(force_N=case[branch]["force_N"],
                        torque_Nm=case[branch]["actuation"]["projected"][case[branch]["model"]["ids"][5]])
                        for branch in BRANCHES}
            data.append(dict(group=case["group"], setting=setting, anchor=case["anchor"],
                             frame=case["frame"], measured=measured, forecasts=forecasts))
    if len(data) != 24:
        raise RuntimeError(f"Expected 24 paired cases, got {len(data)}")
    scores = {}
    for name in MODELS:
        rows = {}
        for anchor in ("establish", "sustained"):
            cases = [c for c in data if c["anchor"] == anchor]
            y = np.asarray([[c["measured"][b]["force_N"] for b in BRANCHES] for c in cases])
            p = np.asarray([[c["forecasts"][b][name]["force_N"] for b in BRANCHES] for c in cases])
            t = np.asarray([c["measured"]["nominal"]["torque_Nm"] for c in cases])
            u = np.asarray([c["forecasts"]["nominal"][name]["torque_Nm"] for c in cases])
            rows[anchor] = dict(n=len(cases), nominal_bilateral=int(np.all(p[:, 0] > CONTACT_N, axis=1).sum()),
                drive_off_unloads=int((p[:, 1, 1] <= CONTACT_N).sum()),
                nominal_sustained_band=int(np.all((p[:, 0] >= SUSTAINED_BAND_N[0]) &
                                                 (p[:, 0] <= SUSTAINED_BAND_N[1]), axis=1).sum()),
                force_mae_N=np.abs(p-y).mean(axis=0).tolist(),
                nominal_torque_mae_Nm=float(np.abs(t-u).mean()))
        scores[name] = rows
    return dict(scores=scores, cases=data, input_sha256=files)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    for name in ("folder", "source", "out"):
        parser.add_argument(name, type=Path)
    args = parser.parse_args()
    result = run(args.folder, args.source)
    with args.out.open("x", encoding="utf-8") as stream:
        json.dump(result, stream, indent=2)
    print(json.dumps(result["scores"], indent=2))
