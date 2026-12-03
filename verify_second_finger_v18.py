"""Verify the closure entry and reset route on the unmodified v18 scene."""

import argparse
import json
from pathlib import Path
import sys
import time

import numpy as np


def run(out, visible, centered, capture_first_touch=False, approach_speed=.005,
        standoff_m=.08, entry_gap_max=.003, vertical_aim=0.):
    sys.argv = [sys.argv[0], "--out", str(out), "--tag", "second_finger"]
    if not visible:
        sys.argv.append("--headless")
    import auto_skill_v18 as v
    from first_touch_v18 import contacts, contact_views, state

    trace = (out / "trace.jsonl").open("w", encoding="utf-8")
    result = {"pass": False}
    arm = v.Q_PRE[:5]
    frame = 0
    panel = status = detail = None
    if visible:
        import carb.settings
        import omni.timeline
        import omni.ui as ui
        from isaacsim.core.rendering_manager import ViewportManager

        timeline = omni.timeline.get_timeline_interface()
        timeline.set_auto_update(False)
        settings = carb.settings.get_settings()
        player_setting = "/app/player/playSimulations"
        panel = ui.Window("Fixed Finger Verification", width=430, height=155)
        with panel.frame, ui.VStack(spacing=6):
            status = ui.Label("Preparing the v18 contact scene")
            detail = ui.Label("Fixed / moving finger normal force")

    def pump_viewport():
        playing = settings.get(player_setting)
        settings.set_bool(player_setting, False)
        try:
            v.app.update()
        finally:
            settings.set(player_setting, playing)

    def review_result():
        # Keep the finished physics state while Kit services the viewport.
        root_before = v.robot.root_view.get_root_transforms().numpy().copy()
        object_before = v.payload.root_view.get_transforms().numpy().copy()
        v.sim.pause()
        timeline.pause()
        deadline = time.monotonic() + 180
        checked = False
        while v.app.is_running() and time.monotonic() < deadline:
            if timeline.is_playing():
                timeline.pause()
            pump_viewport()
            if not checked and time.monotonic() >= deadline - 175:
                root_after = v.robot.root_view.get_root_transforms().numpy()
                object_after = v.payload.root_view.get_transforms().numpy()
                root_drift = float(np.linalg.norm(root_after[0, :3] - root_before[0, :3]))
                object_drift = float(np.linalg.norm(object_after[0, :3] - object_before[0, :3]))
                stationary = max(root_drift, object_drift) <= .0001 and not timeline.is_playing()
                report(inspection=dict(paused=not timeline.is_playing(),
                                       verified_after_wall_s=5, stationary=stationary,
                                       root_drift_m=root_drift, object_drift_m=object_drift,
                                       root_z_m=float(root_after[0, 2]),
                                       object_z_m=float(object_after[0, 2])))
                status.text = ("PAUSED | verified physical lift" if result["pass"] and stationary
                               else "STOPPED | inspect result")
                checked = True

    def report(**items):
        result.update(items)
        (out / "summary.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
        print(items, flush=True)
        if status is not None and "pass" in items:
            status.text = "PASS | physical lift and hold" if items["pass"] else "FAIL | lift and hold"

    def measure():
        pose = v.tool_pose()
        obj = v.payload_pos()
        local = (obj - pose["pf"]) @ pose["rf"]
        surfaces = pose["surfaces"]
        gaps = net = None
        if surfaces is not None:
            orientation = v.rotation(v.payload.data.root_quat_w.torch[0].cpu().numpy())
            half_width = v.PAYLOAD_SIZE / 2 * np.abs(pose["rf"][:, 0] @ orientation).sum()
            gaps = np.array([local[0] - surfaces[0], surfaces[1] - local[0]])
            net = gaps - half_width
        return pose, obj, local, gaps, net

    def step(phase, g=.95, requested=None):
        nonlocal frame
        if requested is None:
            v.sink.command(arm, g)
        else:
            force = v.contact_forces()
            angle = float(v.read_state()[-1][5])
            v.sink.command_angle(arm, v.guard.update(requested, angle, force))
        v.apply_physics()
        frame += 1
        if visible and frame % 15 == 0:
            v.sim.render()
            pump_viewport()
        pose, obj, local, gaps, net = measure()
        root, eul, lin, _, q = v.read_state()
        force = v.contact_forces()
        row = dict(frame=frame, t=frame*v.DT, phase=phase, obj=obj.tolist(),
                   local=local.tolist(), root=root.tolist(), ref=v.flight.ref.tolist(),
                   center_gaps=None if gaps is None else gaps.tolist(),
                   clearances=None if net is None else net.tolist(),
                   aperture_m=None if gaps is None else float(gaps.sum()),
                   g=g, grip_rad=float(q[5]), grip_cmd_rad=float(v.sink.last[5]),
                   force_N=force, torque_Nm=float(v.contact_torque()),
                   height_error_m=float(root[2] - v.flight.ref[2]))
        trace.write(json.dumps(row) + "\n")
        if status is not None and frame % 12 == 0:
            status.text = phase.replace("_", " ")
            detail.text = f"Fixed {force[0]:.3f} N | moving {force[1]:.3f} N"
        if max(force) > 4 or np.max(np.abs(eul[:2])) > np.radians(15):
            raise RuntimeError(f"Safety limit in {phase}: {row}")
        return pose, obj, local, gaps, net, row

    def approach(label):
        reset = v.reset_trial()
        report(**{label + "_reset": reset})
        for _ in range(180):
            sample = step(label + "_pose")
        pose, obj, _, _, _, _ = sample
        origin = obj.copy()
        direction = -pose["rf"][:, 2].copy()
        direction[2] = 0
        direction /= np.linalg.norm(direction)
        offset = (pose["grip_world"] - v.read_state()[0] if centered
                  else pose["offset"] - pose["rf"][:, 0] * .0035)
        standoff = obj - direction * standoff_m - offset + [0., 0., vertical_aim]
        if visible:
            ViewportManager.set_camera_view(
                "/OmniverseKit_Persp",
                eye=tuple(obj + [.58, -.68, .36]), target=tuple(obj + [-.14, 0, .15]),
            )
        for name, target, frames in (
            ("transit", standoff + [0, 0, .14], 720), ("standoff", standoff, 300)
        ):
            for _ in range(frames):
                v.flight.ref[:] = v.slew_ref(v.flight.ref, target, v.DT, vh=.24, vv=.16)
                sample = step(label + "_" + name)
        start_error = float(np.linalg.norm(sample[0]["tool_world"] - origin))
        report(**{label + "_standoff_error_m": start_error})
        progress = standoff_m
        lateral_shift = 0.
        for _ in range(5400 if centered else 3600):
            pose, _, _, _, _, _ = sample
            anchor = pose["tool_world"] - pose["rf"][:, 0] * .0035
            desired = origin - direction * progress + [0., 0., vertical_aim]
            gain = 2.
            if centered:
                center = pose["grip_world"]
                delta = float((anchor - center) @ pose["rf"][:, 0])
                if progress == 0 and np.linalg.norm(desired-center) < .002:
                    lateral_shift = max(lateral_shift, .00001)
                if lateral_shift:
                    lateral_shift = min(abs(delta), lateral_shift + .0015*v.DT)
                anchor = center + np.sign(delta)*lateral_shift*pose["rf"][:, 0]
                gain = .30
            error = desired - anchor
            if np.linalg.norm(error) < (.012 if centered else .004):
                progress = max(0., progress - approach_speed * v.DT)
            v.flight.ref[:] += np.clip(gain * error, -.015, .015) * v.DT
            sample = step(label + "_approach")
            _, obj, local, gaps, net, row = sample
            if np.linalg.norm(obj-origin) > .002:
                report(**{label + "_failure": "object moved during approach",
                          label + "_last": row})
                return None
            if (net is not None and .00035 <= net[0] <= entry_gap_max and net[1] >= .001
                    and abs(local[1]) <= .002 and abs(local[2] + v.GRIP_DEPTH) <= .002
                    and max(row["force_N"]) < .01):
                row["legacy_permits"] = bool(np.all((0 < gaps) & (gaps < .001)))
                row["corrected_permits"] = True
                report(**{label + "_entry": row})
                return obj.copy(), row
        report(**{label + "_failure": "entry timeout", label + "_last": row})
        return None

    try:
        if capture_first_touch:
            report(approach_parameters=dict(speed_m_s=approach_speed, standoff_m=standoff_m,
                                            entry_gap_max_m=entry_gap_max, vertical_aim_m=vertical_aim))
        views = contact_views(v) if capture_first_touch else None
        first = approach("initial")
        if first is None:
            return False
        if not capture_first_touch:
            report(injected_abort_frame=first[1]["frame"])
        entry = first if capture_first_touch else approach("reentry")
        if entry is None:
            return False
        origin, row = entry
        v.guard.enabled = True
        v.guard.target = row["grip_rad"]
        streak = 0
        peak = np.zeros(2)
        travel = 0.
        torque = 0.
        first_touch = None
        for index in range(360):
            g = .95 * max(0., 1 - (index + 1)/180)
            before = state(v) if capture_first_touch and first_touch is None else None
            _, obj, _, _, _, row = step("close", g, v.channel.angle(g))
            force = np.asarray(row["force_N"])
            if first_touch is None and max(force) > .01:
                first_touch = row
                report(first_touch=row)
                if capture_first_touch:
                    touch = contacts(v, views)
                    if not any(touch.values()):
                        raise RuntimeError("Filtered force without detailed PhysX contacts")
                    report(first_touch_capture=dict(before=before, after=state(v),
                                                    contacts=touch, close_index=index, g=g))
                    return True
            travel = max(travel, float(np.linalg.norm(obj-origin)))
            torque = max(torque, abs(row["torque_Nm"]))
            peak = np.maximum(peak, force)
            streak = streak + 1 if min(force) > .01 else 0
            if streak >= 30 or travel > .002 or torque > .05:
                break
        bilateral = streak >= 30 and travel <= .002 and torque <= .05
        report(closure=dict(pass_bilateral=bilateral, streak=streak, peak_N=peak.tolist(),
                            travel_mm=travel*1000, torque_Nm=torque, last=row))
        if not bilateral:
            return False
        start = v.flight.ref.copy()
        requested = v.channel.angle(g)
        hold = []
        for index in range(420):
            u = min(1., (index+1)/240)
            v.flight.ref[:] = start + [0., 0., .12*u*u*(3 - 2*u)]
            *_, row = step("lift" if index < 240 else "hold", g, requested)
            if index >= 240:
                hold.append(row)
        lift = (min(row["obj"][2] for row in hold) - origin[2])*1000
        local = np.asarray([row["local"] for row in hold])
        slip = float(np.linalg.norm(local - local[0], axis=1).max()*1000)
        contact = float(np.mean([min(row["force_N"]) > .01 for row in hold]))
        height = max(abs(row["height_error_m"]) for row in hold)*1000
        passed = lift >= 80 and slip < 5 and contact > .95
        report(**{"pass": passed}, lift_mm=float(lift), slip_mm=slip,
               bilateral_hold_fraction=contact, hold_height_peak_mm=height)
        return passed
    except Exception:
        import traceback
        traceback.print_exc()
        raise
    finally:
        trace.close()
        if panel is not None:
            status.text = "PAUSED | verifying display state" if result["pass"] else "STOPPED"
            review_result()
        v.app.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--visible", action="store_true")
    parser.add_argument("--centered", action="store_true")
    parser.add_argument("--capture-first-touch", action="store_true")
    parser.add_argument("--approach-speed", type=float, default=.005)
    parser.add_argument("--standoff-m", type=float, default=.08)
    parser.add_argument("--entry-gap-max", type=float, default=.003)
    parser.add_argument("--vertical-aim", type=float, default=0.)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)
    sys.exit(0 if run(args.out.resolve(), args.visible, args.centered, args.capture_first_touch,
                      args.approach_speed, args.standoff_m, args.entry_gap_max, args.vertical_aim) else 1)
