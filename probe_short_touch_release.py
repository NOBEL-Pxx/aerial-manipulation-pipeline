"""Induce a short fixed-finger contact with a recorded, contact-triggered pulse."""

import argparse
import json
from pathlib import Path
import sys
import time

import numpy as np

from compare_first_touch_bases import add_force, trial
from first_touch_v18 import contact_views
from replay_contact_event_window import SETTINGS, restart


def run(out, capture, setting, amplitude, duration, visible=False):
    sys.argv = [sys.argv[0], "--out", str(out), "--tag", "short_touch_release"]
    if not visible:
        sys.argv.append("--headless")
    import auto_skill_v18 as v

    fired, pulse_axis = None, None
    applied = []

    def show(frame):
        label.text = f"Frame {frame}/30 | Fixed {v.contact_forces()[0]*1000:.1f} mN"
        v.sim.render()
        v.app.update()

    def intervene(scene, frame, env):
        nonlocal fired, pulse_axis
        if pulse_axis is None:
            pulse_axis = scene.tool_pose()["rf"][:,0].copy()
            pulse_axis[2] = 0
            pulse_axis /= np.linalg.norm(pulse_axis)
        if fired is None and scene.contact_forces()[0] > .01:
            fired = frame
        force = amplitude if fired is not None and frame-fired < duration else 0.
        if force:
            add_force(scene.payload, pulse_axis*force, env)
        applied.append(dict(frame=frame, additional_load_N=force))

    try:
        before, after = restart(v, SETTINGS[setting])
        if visible:
            import carb.settings
            import omni.timeline
            import omni.ui as ui
            from isaacsim.core.rendering_manager import ViewportManager

            timeline = omni.timeline.get_timeline_interface()
            timeline.set_auto_update(False)
            carb.settings.get_settings().set_bool("/app/player/playSimulations", False)
            panel = ui.Window("Fixed Finger | Short Touch and Release", width=510, height=140)
            with panel.frame, ui.VStack():
                ui.Label(f"{setting} | +{amplitude:.2f} N for {duration} frames")
                label = ui.Label("Replaying matched first touch")
            obj = np.asarray(capture["after"]["payload"][:3])
            ViewportManager.set_camera_view("/OmniverseKit_Persp",
                eye=tuple(obj+[.58,-.68,.36]), target=tuple(obj+[-.14,0,.15]))
        row = trial(v, capture, "underactuated", .130, contact_views(v), show if visible else None, detailed=True,
                    intervention=intervene, frames=30)
        usable = [r for r in row["rows"] if not r["aborted"]]
        arrival = next((r["k"] for r in usable if r["force_N"][0]>.01), None)
        end = None if arrival is None else next(
            (r["k"] for r in usable[arrival:] if r["force_N"][0]<=.01), None)
        loss = (None if end is None else next(
            (usable[i]["k"] for i in range(end-1,len(usable)-2)
             if all(r["force_N"][0]<=.01 for r in usable[i:i+3])), None))
        short = bool(row["match"]["valid"] and arrival and end and loss==end and end-arrival<=2
                     and row["onset"] is None)
        result = dict(setting=setting, iteration_before=before, iteration_after=after,
                      baseline_load_N=.130, additional_load_N=amplitude, duration_frames=duration,
                      pulse_start_frame=fired, axis=pulse_axis.tolist(), input_log=applied,
                      arrival_frame=arrival, release_frame=end, confirmed_release_start=loss,
                      short_touch_release=short, trial=row)
        (out/"episode.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
        print(setting, amplitude, arrival, end, loss, short, row["onset"], row["aborted"], flush=True)
        if visible:
            v.sim.pause()
            timeline.pause()
            label.text = f"PAUSED | Fixed touch {arrival} | Release {end} | Short touch {short}"
            root0 = v.robot.root_view.get_root_transforms().numpy().copy()
            obj0 = v.payload.root_view.get_transforms().numpy().copy()
            start = time.monotonic()
            while v.app.is_running() and time.monotonic()-start < 180:
                if timeline.is_playing():
                    timeline.pause()
                v.app.update()
                if "inspection" not in result and time.monotonic()-start >= 5:
                    result["inspection"] = dict(paused=not timeline.is_playing(),
                        root_drift_m=float(np.linalg.norm(v.robot.root_view.get_root_transforms().numpy()[0,:3]-root0[0,:3])),
                        object_drift_m=float(np.linalg.norm(v.payload.root_view.get_transforms().numpy()[0,:3]-obj0[0,:3])))
                    (out/"episode.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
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
    parser.add_argument("--setting", choices=SETTINGS, required=True)
    parser.add_argument("--amplitude", type=float, required=True)
    parser.add_argument("--duration", type=int, default=2)
    parser.add_argument("--visible", action="store_true")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)
    capture = json.loads(args.capture.read_bytes())["first_touch_capture"]
    run(args.out.resolve(), capture, args.setting, args.amplitude, args.duration, args.visible)
