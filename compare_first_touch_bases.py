"""Matched first-contact, calibration, and held-out second-finger experiments."""

import argparse
import json
from pathlib import Path
import sys
import time

import numpy as np
import torch

from first_touch_v18 import contacts, contact_views, state


CAL = (-.20, 0., .20)
HOLDOUT = (-.28, -.12, .12, .28)
HORIZONS = (9, 18, 30)


def tensor(values):
    return torch.tensor([values], dtype=torch.float32)


def restore(v, snapshot, fixed):
    root, obj = snapshot["root"], snapshot["payload"]
    v.robot.write_root_link_pose_to_sim_index(root_pose=tensor(root[:7]))
    v.robot.write_root_link_velocity_to_sim_index(
        root_velocity=tensor([0.] * 6 if fixed else root[7:]))
    v.robot.write_joint_state_to_sim(tensor(snapshot["joint_pos"]), tensor(snapshot["joint_vel"]))
    v.payload.write_root_link_pose_to_sim_index(root_pose=tensor(obj[:7]))
    v.payload.write_root_link_velocity_to_sim_index(root_velocity=tensor(obj[7:]))
    v.flight.ref[:] = snapshot["ref"]
    v.flight.ref_velocity[:] = snapshot["ref_velocity"]
    v.flight.zi, v.flight.xi_x, v.flight.xi_y = snapshot["integrators"]
    rate = snapshot["filtered_rate"]
    v.flight.filtered_rate = None if rate is None else torch.tensor(rate, dtype=torch.float32)
    v.sink.last[:] = snapshot["joint_target"]
    v.guard.enabled = True
    v.guard.target = snapshot["guard_target"]
    v.guard.filtered[:] = snapshot["guard_filtered"]
    v.guard.opening = snapshot["guard_opening"]
    v.sensor_f.reset()
    v.sensor_m.reset()
    v.sim.forward()
    v.scene.update(v.DT)


def pin(v, pose):
    from pxr import Gf, UsdPhysics

    joint = UsdPhysics.FixedJoint.Define(v.sim.stage, "/World/FirstTouchFixedBase")
    joint.CreateBody1Rel().SetTargets(["/World/envs/env_0/Follower/base_link"])
    joint.CreateExcludeFromArticulationAttr(True)
    joint.CreateLocalPos0Attr(Gf.Vec3f(*pose[:3]))
    joint.CreateLocalRot0Attr(Gf.Quatf(pose[6], Gf.Vec3f(*pose[3:6])))
    joint.CreateLocalPos1Attr(Gf.Vec3f(0))
    joint.CreateLocalRot1Attr(Gf.Quatf(1))
    return joint


def add_force(asset, force, index):
    asset.permanent_wrench_composer.add_forces_and_torques_index(
        forces=tensor(force.tolist()).reshape(1, 1, 3),
        torques=torch.zeros(1, 1, 3), body_ids=(0,), env_ids=index, is_global=True)


def first_positive(manifold):
    moving = manifold["moving"]
    return max(moving, key=lambda x: x["normal_force_N"]) if moving else None


def matching(reference, observed):
    if observed is None:
        return dict(valid=False, reason="no moving-finger contact")
    point_error = float(np.linalg.norm(np.subtract(reference["point_m"], observed["point_m"])))
    angle = float(np.degrees(np.arccos(np.clip(np.dot(reference["normal_w"], observed["normal_w"]), -1, 1))))
    speed = abs(reference["relative_normal_velocity_m_s"] - observed["relative_normal_velocity_m_s"])
    return dict(valid=point_error <= .002 and angle <= 15 and speed <= .020,
                point_error_m=point_error, normal_error_deg=angle, speed_error_m_s=speed)


def trial(v, capture, mode, load, views, show=None, detailed=False, local_model=False,
          intervention=None, observe=None, frames=None, observe_input=None, live_touch=False,
          stop_after_step=None):
    fixed = mode == "fixed"
    if not live_touch:
        restore(v, capture["before"], fixed)
    index = capture["close_index"]
    env = torch.tensor([0])

    def step(k, disturbance=None, direct=None):
        g = .95 * max(0., 1 - (k + 1)/180)
        grip = float(v.robot.data.joint_pos.torch[0, v.ids[5]])
        target = v.guard.update(v.channel.angle(g), grip, v.contact_forces())
        v.sink.command_angle(v.Q_PRE[:5], target)
        collective, _, _ = v.flight.apply()
        v.payload.permanent_wrench_composer.reset()
        if disturbance is not None:
            add_force(v.payload, disturbance, env)
        if direct is not None:
            add_force(v.robot, direct, env)
        if intervention is not None and k > index:
            intervention(v, k-index, env)
        if observe_input is not None:
            observe_input(v, k-index)
        v.robot.write_data_to_sim()
        v.payload.write_data_to_sim()
        v.sim.step(render=False)
        v.scene.update(v.DT)
        if show is not None:
            show(k-index)
        return collective

    if not live_touch:
        step(index)
    observed = contacts(v, views)
    if observe is not None:
        observe(v, 0, observed)
    dynamics = None
    if local_model:
        from contact_local_dynamics import snapshot_model

        dynamics = snapshot_model(v, observed)
    touch = state(v)
    match = matching(first_positive(capture["contacts"]), first_positive(observed))
    force = v.contact_forces()
    touch_force = force
    if force[1] <= .01 or force[0] > .01:
        match.update(valid=False, reason="first-side force mismatch")
    pose = v.tool_pose()
    axis = pose["rf"][:, 0].copy()
    axis[2] = 0
    axis /= np.linalg.norm(axis)
    root0 = np.asarray(capture["before"]["root"][:7])
    obj0 = v.payload_pos()
    initial_offset = float((obj0 - np.asarray(touch["root"][:3])) @ axis)
    streak = 0
    onset = None
    rows = []
    aborted = False
    propulsion_velocity = propulsion_displacement = 0.
    for k in range(1, (max(HORIZONS) if frames is None else frames) + 1):
        root, _, vel, _, _ = v.read_state()
        root_rotation = v.rotation(v.robot.data.root_quat_w.torch[0].numpy())
        obj = v.payload_pos()
        obj_vel = v.payload.data.root_lin_vel_w.torch[0].numpy()
        correction = float(np.clip(100*((obj-root) @ axis - initial_offset)
                                   + 6*((obj_vel-vel) @ axis), -.6, .6))
        direct_force = correction if mode == "direct" else 0.
        collective = step(index + k, load*axis, correction*axis if mode == "direct" else None)
        thrust_along_axis = float(collective * (root_rotation[:, 2] @ axis))
        if not fixed:
            acceleration = (thrust_along_axis + direct_force) / v.flight.mass
            propulsion_displacement += propulsion_velocity*v.DT + .5*acceleration*v.DT**2
            propulsion_velocity += acceleration*v.DT
        pose, obj = v.tool_pose(), v.payload_pos()
        orientation = v.rotation(v.payload.data.root_quat_w.torch[0].numpy())
        support = v.PAYLOAD_SIZE / 2 * np.abs(pose["rf"][:, 0] @ orientation).sum()
        gap = pose["obj_rel_x"] - pose["surfaces"][0] - support if pose["surfaces"] else None
        force = v.contact_forces()
        aborted = np.linalg.norm(obj-obj0) > .015 or max(force) > 4
        streak = streak + 1 if min(force) > .01 and not aborted else 0
        if streak == 3 and onset is None:
            onset = k
        root = v.robot.data.root_link_state_w.torch[0, :7].numpy()
        rows.append(dict(k=k, gap_m=None if gap is None else float(gap),
                         force_N=force, obj=obj.tolist(), root=root.tolist(),
                         direct_N=direct_force, rotor_horizontal_N=thrust_along_axis,
                         propulsion_only_displacement_m=None if fixed else propulsion_displacement))
        if detailed or observe is not None:
            manifold = contacts(v, views)
        if detailed:
            rows[-1]["manifold"] = manifold
            rows[-1]["aborted"] = bool(aborted)
        if observe is not None:
            observe(v, k, manifold)
        if aborted or (stop_after_step is not None and stop_after_step(rows[-1])):
            break
    base_motion = max(float(np.linalg.norm(np.subtract(row["root"][:3], root0[:3]))) for row in rows)
    base_rotation = max(float(np.degrees(2*np.arccos(np.clip(abs(np.dot(row["root"][3:], root0[3:])), 0, 1))))
                        for row in rows)
    if fixed and (base_motion > .0002 or base_rotation > .2):
        match.update(valid=False, reason="fixed-base pose moved")
    return dict(mode=mode, load_N=load, match=match, touch=touch, manifold=observed,
                local_dynamics=dynamics,
                touch_force_N=touch_force, onset=onset, rows=rows,
                aborted=bool(aborted), max_base_motion_m=base_motion, max_base_rotation_deg=base_rotation)


def fit(calibration):
    valid = [row for row in calibration if row["match"]["valid"]]
    contact_gaps = [row["rows"][row["onset"]-1]["gap_m"] for row in valid if row["onset"] is not None]
    contact_gaps = [gap for gap in contact_gaps if gap is not None]
    if len(valid) != len(CAL) or not contact_gaps:
        return None
    coefficients = []
    for k in range(max(HORIZONS)):
        samples = [(row["load_N"], row["rows"][k]["gap_m"])
                   for row in valid if k < len(row["rows"]) and row["rows"][k]["gap_m"] is not None]
        if len(samples) < 2:
            break
        dose, gap = np.asarray(samples).T
        coefficients.append(np.linalg.lstsq(np.column_stack((np.ones(len(dose)), dose)), gap, rcond=None)[0].tolist())
    return dict(coefficients=coefficients, threshold_m=float(np.median(contact_gaps)),
                nominal_onset=next(row["onset"] for row in valid if row["load_N"] == 0.))


def predict(model, dose, horizon):
    if model is None:
        return None
    gaps = [b + dose*a for b, a in model["coefficients"][:horizon]]
    if any(max(gaps[i-2:i+1]) <= model["threshold_m"] for i in range(2, len(gaps))):
        return True
    return False if len(gaps) == horizon else None


def run(out, capture):
    sys.argv = [sys.argv[0], "--out", str(out), "--tag", "first_touch_ab", "--headless"]
    import auto_skill_v18 as v

    results = {}
    try:
        views = contact_views(v)
        for mode in ("underactuated", "direct", "fixed"):
            if mode == "fixed":
                root = capture["before"]["root"]
                if np.linalg.norm(root[7:10]) > .005 or np.linalg.norm(root[10:]) > .02:
                    results[mode] = {"ineligible": "first-touch root velocity outside stationary subset"}
                    break
                pin(v, root[:7])
            calibration = [trial(v, capture, mode, dose, views) for dose in CAL]
            model = fit(calibration)
            entry = dict(calibration=calibration, model=model, held_out=[])
            results[mode] = entry
            (out / "comparison.json").write_text(json.dumps(results, indent=2), encoding="utf-8")
            print(mode, "cal", [(r["load_N"], r["match"], r["onset"]) for r in calibration], flush=True)
            for dose in HOLDOUT:
                forecasts = {h: predict(model, dose, h) for h in HORIZONS}
                observed = trial(v, capture, mode, dose, views)
                observed["scores"] = {
                    h: dict(predicted=forecasts[h],
                            actual=observed["onset"] is not None and observed["onset"] <= h,
                            nominal=None if model is None else
                            model["nominal_onset"] is not None and model["nominal_onset"] <= h)
                    for h in HORIZONS
                }
                entry["held_out"].append(observed)
                (out / "comparison.json").write_text(json.dumps(results, indent=2), encoding="utf-8")
                print(mode, dose, observed["match"], observed["scores"], flush=True)
    except Exception:
        import traceback
        traceback.print_exc()
        raise
    finally:
        (out / "comparison.json").write_text(json.dumps(results, indent=2), encoding="utf-8")
        v.app.close()


def replay(out, capture, mode, load):
    sys.argv = [sys.argv[0], "--out", str(out), "--tag", "first_touch_replay"]
    import auto_skill_v18 as v
    import carb.settings
    from isaacsim.core.rendering_manager import ViewportManager
    import omni.timeline
    import omni.ui as ui

    timeline = omni.timeline.get_timeline_interface()
    timeline.set_auto_update(False)
    settings = carb.settings.get_settings()
    setting = "/app/player/playSimulations"
    prior = settings.get_as_bool(setting)
    panel = ui.Window("Matched First Touch", width=380, height=135)
    with panel.frame, ui.VStack(spacing=6):
        ui.Label(f"{mode} | object load {load:+.2f} N")
        label = ui.Label("Replaying contact")
    obj = np.asarray(capture["after"]["payload"][:3])
    ViewportManager.set_camera_view("/OmniverseKit_Persp", eye=tuple(obj+[.58,-.68,.36]),
                                   target=tuple(obj+[-.14,0,.15]))

    def show(frame):
        fixed, moving = v.contact_forces()
        label.text = f"Frame {frame} | Fixed {fixed:.3f} N | Moving {moving:.3f} N"
        v.sim.render()
        v.app.update()

    try:
        settings.set_bool(setting, False)
        if mode == "fixed":
            pin(v, capture["before"]["root"][:7])
        row = trial(v, capture, mode, load, contact_views(v), show, detailed=True, local_model=True)
        (out / "replay.json").write_text(json.dumps(row, indent=2), encoding="utf-8")
        v.sim.pause()
        timeline.pause()
        verdict = (f"bilateral at frame {row['onset']}" if row["onset"] is not None
                   else "bilateral contact not established")
        label.text = f"PAUSED | {verdict}"
        root_before = v.robot.root_view.get_root_transforms().numpy().copy()
        obj_before = v.payload.root_view.get_transforms().numpy().copy()
        deadline = time.monotonic() + 180
        checked = False
        while v.app.is_running() and time.monotonic() < deadline:
            if timeline.is_playing():
                timeline.pause()
            v.app.update()
            if not checked and time.monotonic() >= deadline - 175:
                root_after = v.robot.root_view.get_root_transforms().numpy()
                obj_after = v.payload.root_view.get_transforms().numpy()
                row["inspection"] = dict(
                    paused=not timeline.is_playing(),
                    root_drift_m=float(np.linalg.norm(root_after[0, :3] - root_before[0, :3])),
                    object_drift_m=float(np.linalg.norm(obj_after[0, :3] - obj_before[0, :3])),
                )
                (out / "replay.json").write_text(json.dumps(row, indent=2), encoding="utf-8")
                checked = True
    finally:
        settings.set_bool(setting, prior)
        v.app.close()


def isolated(out, capture, mode, load):
    sys.argv = [sys.argv[0], "--out", str(out), "--tag", "first_touch_isolated", "--headless"]
    import auto_skill_v18 as v

    try:
        if mode == "fixed":
            root = capture["before"]["root"]
            if np.linalg.norm(root[7:10]) > .005 or np.linalg.norm(root[10:]) > .02:
                raise ValueError("Fixed replay requires a near-stationary initial base")
            pin(v, root[:7])
        row = trial(v, capture, mode, load, contact_views(v), detailed=True)
        (out / "isolated.json").write_text(json.dumps(row, indent=2), encoding="utf-8")
        print(mode, load, row["match"], "bilateral", row["onset"], flush=True)
    except Exception:
        import traceback
        traceback.print_exc()
        raise
    finally:
        v.app.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--capture", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    modes = ("underactuated", "direct", "fixed")
    variants = parser.add_mutually_exclusive_group()
    variants.add_argument("--replay", choices=modes)
    variants.add_argument("--isolated", choices=modes)
    parser.add_argument("--load", type=float, default=0.)
    args = parser.parse_args()
    capture = json.loads(args.capture.read_text(encoding="utf-8"))["first_touch_capture"]
    args.out.mkdir(parents=True, exist_ok=False)
    if args.replay:
        replay(args.out.resolve(), capture, args.replay, args.load)
    elif args.isolated:
        isolated(args.out.resolve(), capture, args.isolated, args.load)
    else:
        run(args.out.resolve(), capture)
