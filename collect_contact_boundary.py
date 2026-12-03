"""Collect grouped matched PhysX interventions around a grasp boundary."""

import argparse
from copy import deepcopy
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation

from compare_first_touch_bases import trial
from contact_boundary_protocol import DOSES, GROUPS, split
from contact_impulse_step import contact_system
from first_touch_v18 import contact_views, manifold
from replay_contact_event_window import SETTINGS, restart


def transformed(capture, yaw, speed):
    case = deepcopy(capture)
    pivot = np.asarray(capture["before"]["payload"][:3])
    rot = Rotation.from_euler("z", yaw, degrees=True)
    loaded = max(capture["contacts"]["moving"], key=lambda point: point["normal_force_N"])
    n = rot.apply(loaded["normal_w"])

    def position(point):
        return (pivot + rot.apply(np.asarray(point)-pivot)).tolist()

    for snapshot in (case["before"], case["after"]):
        for label in ("root", "payload"):
            state = snapshot[label]
            state[:3] = position(state[:3])
            state[3:7] = (rot * Rotation.from_quat(state[3:7])).as_quat().tolist()
            state[7:10] = rot.apply(state[7:10]).tolist()
            state[10:13] = rot.apply(state[10:13]).tolist()
        snapshot["ref"] = position(snapshot["ref"])
        snapshot["ref_velocity"] = rot.apply(snapshot["ref_velocity"]).tolist()
        iz, ix, iy = snapshot["integrators"]
        x, y, _ = rot.apply([ix, iy, 0.])
        snapshot["integrators"] = [iz, x, y]
    case["before"]["root"][7:10] = (np.asarray(case["before"]["root"][7:10])+speed*n).tolist()
    for points in case["contacts"].values():
        for point in points:
            point["point_m"] = position(point["point_m"])
            for key in ("normal_w", "finger_velocity_m_s", "object_velocity_m_s"):
                point[key] = rot.apply(point[key]).tolist()
    return case


def run(out, capture, setting, group_only=None, doses=DOSES, split_only=None, independent=None):
    sys.argv = [sys.argv[0], "--out", str(out), "--tag", "contact_boundary", "--headless"]
    import auto_skill_v18 as v
    from isaaclab_physx.physics import PhysxManager

    try:
        v.STUB.yaw_follow = independent is None
        groups = GROUPS if independent is None else {group: (0., 0.) for group in independent}
        for group, (yaw, speed) in groups.items():
            if group_only is not None and group != group_only:
                continue
            if split_only is not None and split(group) != split_only:
                continue
            case = transformed(capture, yaw, speed) if independent is None else independent[group]
            if independent is not None:
                yaw = float(Rotation.from_quat(case["before"]["root"][3:7]).as_euler("xyz", degrees=True)[2])
            for dose in doses:
                name = f"{group}_{dose:+.3f}"
                target = out/f"{name}.json"
                if target.exists():
                    raise FileExistsError(target)
                before, after = restart(v, SETTINGS[setting])
                v.flight.yaw_des = float(Rotation.from_quat(case["before"]["root"][3:7]).as_euler("xyz")[2])
                v.flight.yaw_init_done = True
                v.flight.yaw_rate_cmd = v.flight.yaw_rate_des = 0.
                views = contact_views(v)
                support = PhysxManager.get_physics_sim_view().create_rigid_contact_view(
                    "/World/envs/env_0/Payload", filter_patterns=["/World/GraspPost"],
                    max_contact_data_count=64)
                aux = []
                initial = {}

                def observe_input(scene, frame):
                    if frame != 0:
                        return
                    witness = max(case["contacts"]["moving"], key=lambda p: p["normal_force_N"])
                    point, normal = np.asarray(witness["point_m"]), np.asarray(witness["normal_w"])
                    finger = scene.robot.data.body_com_state_w.torch[0, scene.MOVING_BODY].numpy()
                    obj = scene.payload.data.root_com_state_w.torch[0].numpy()
                    vf = finger[7:10] + np.cross(finger[10:], point-finger[:3])
                    vo = obj[7:10] + np.cross(obj[10:], point-obj[:3])
                    initial["precontact_normal_speed_m_s"] = float((vf-vo)@normal)

                def observe(scene, frame, contact):
                    obj = scene.payload.data.root_com_state_w.torch[0].numpy()
                    post = manifold(support, scene.DT, obj, np.zeros(13))
                    grip = scene.ids[5]
                    q = scene.robot.data.joint_pos.torch[0, grip]
                    qd = scene.robot.data.joint_vel.torch[0, grip]
                    aux.append(dict(k=frame, gripper_rad=float(q), gripper_rad_s=float(qd),
                                    guard_target_rad=float(scene.sink.last[5]),
                                    support_force_N=sum(p["normal_force_N"] for p in post)))
                    if frame == 0 and contact["moving"] and contact["fixed"] and post:
                        moving = max(contact["moving"], key=lambda p: p["normal_force_N"])
                        fixed = min(contact["fixed"], key=lambda p: p["separation_m"])
                        initial["system"] = contact_system(scene, (moving, fixed), post)
                        axis = scene.tool_pose()["rf"][:, 0].copy()
                        axis[2] = 0.
                        axis /= np.linalg.norm(axis)
                        initial["load_axis"] = axis.tolist()
                        data = scene.robot.data
                        initial["robot_velocity"] = (data.root_com_state_w.torch[0, 7:].tolist()
                                                      + data.joint_vel.torch[0].tolist())
                        initial["object_velocity"] = obj[7:].tolist()
                        initial["stiffness"] = data.joint_stiffness.torch[0].tolist()
                        initial["damping"] = data.joint_damping.torch[0].tolist()
                        initial["gripper_index"] = int(grip)
                        initial["gripper_pd_target_rad"] = float(scene.sink.last[5])

                row = trial(v, case, "underactuated", dose, views, detailed=True, observe=observe,
                            observe_input=observe_input, frames=30)
                result = dict(group=group, split=split(group), yaw_deg=yaw,
                              injected_normal_velocity_m_s=speed, load_N=dose,
                              setting=setting, iteration_before=before, iteration_after=after,
                              initial=initial, dt=v.DT, auxiliary=aux, trial=row)
                target.write_text(json.dumps(result, separators=(",", ":")), encoding="utf-8")
                print(setting, name, row["match"]["valid"], row["onset"], row["aborted"], flush=True)
    except Exception:
        import traceback
        traceback.print_exc()
        raise
    finally:
        v.app.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--capture", type=Path)
    source.add_argument("--independent-approaches", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--setting", choices=SETTINGS, required=True)
    parser.add_argument("--group", choices=GROUPS)
    parser.add_argument("--dose", type=float)
    parser.add_argument("--doses", type=float, nargs="+")
    parser.add_argument("--split", choices=("train", "test"))
    args = parser.parse_args()
    data = None if args.capture is None else args.capture.read_bytes()
    args.out.mkdir(parents=True, exist_ok=False)
    if args.dose is not None and args.doses is not None:
        parser.error("Use either --dose or --doses")
    doses = tuple(args.doses) if args.doses is not None else (args.dose,) if args.dose is not None else DOSES
    independent, accepted, excluded = None, {}, {}
    if args.independent_approaches is not None:
        independent = {}
        for group in ("train_a", "train_b", "train_c", "test_a", "test_b", "test_c", "test_d"):
            path = args.independent_approaches/group/"summary.json"
            if not path.parent.exists():
                continue
            raw = path.read_bytes() if path.exists() else b"{}"
            summary = json.loads(raw)
            snap = summary.get("first_touch_capture")
            if snap is None:
                excluded[group] = "No captured first touch"
            elif summary["first_touch"]["force_N"][1] <= .01 or summary["first_touch"]["force_N"][0] > .01:
                excluded[group] = "First side is not moving-only"
            else:
                independent[group] = snap
                accepted[group] = hashlib.sha256(raw).hexdigest()
        if not independent:
            raise RuntimeError("No qualifying independently approached first touch")
    manifest = {"capture_sha256": None if data is None else hashlib.sha256(data).hexdigest(),
                "accepted_approach_sha256": accepted, "excluded_approaches": excluded, "setting": args.setting,
                "groups": GROUPS, "doses_N": doses, "split": args.split,
                "collector_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                "protocol_sha256": hashlib.sha256(Path("contact_boundary_protocol.py").read_bytes()).hexdigest()}
    (args.out/"manifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")
    run(args.out.resolve(), None if data is None else json.loads(data)["first_touch_capture"],
        args.setting, args.group, doses, args.split, independent)
