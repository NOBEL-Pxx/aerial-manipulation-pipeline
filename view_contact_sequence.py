"""Show the measured approach and two matched contact outcomes in one Isaac Sim window."""

import argparse
import json
from pathlib import Path
import sys
import time

import numpy as np
from scipy.spatial.transform import Rotation

from compare_first_touch_bases import trial
from first_touch_v18 import contact_views, contacts
from replay_contact_event_window import restart
from validate_contact_transitions import force_clocks


LOADS = (-.139, -.145)


def run(source, out):
    summary = json.loads((source/"summary.json").read_bytes())
    capture = summary["first_touch_capture"]
    with (source/"trace.jsonl").open(encoding="utf-8") as file:
        trajectory = [json.loads(line) for line in file]
    obj = np.asarray(capture["after"]["payload"][:3])
    sys.argv = [sys.argv[0], "--out", str(out), "--tag", "contact_sequence"]
    import auto_skill_v18 as v
    import carb.settings
    import omni.timeline
    import omni.ui as ui
    from isaacsim.core.rendering_manager import ViewportManager

    timeline = omni.timeline.get_timeline_interface()
    timeline.set_auto_update(False)
    settings = carb.settings.get_settings()
    settings.set_bool("/app/player/playSimulations", False)
    panel = ui.Window("Grasp Approach and Contact", width=490, height=270)
    queue = []
    overview = (obj+[1.75, -2.25, 1.40], obj+[-.15, -.75, .23])
    close = (obj+[.15, -.23, .12], obj+[-.035, 0, 0])
    results = dict(approach=None, replays={})
    path = out/"inspection.json"

    def camera(view):
        eye, target = view
        ViewportManager.set_camera_view("/OmniverseKit_Persp", eye=tuple(eye), target=tuple(target))

    with panel.frame, ui.VStack(spacing=5):
        title = ui.Label("90-degree mount | Recorded approach")
        phase = ui.Label("Preparing the simulator")
        force_text = ui.Label("Fixed / moving normal force")
        event_text = ui.Label("")
        with ui.HStack(spacing=4):
            ui.Button("Full sequence", clicked_fn=lambda: queue.append("full"))
            ui.Button("Replay success", clicked_fn=lambda: queue.append(LOADS[0]))
            ui.Button("Replay failure", clicked_fn=lambda: queue.append(LOADS[1]))
        with ui.HStack(spacing=4):
            ui.Button("Overview", clicked_fn=lambda: camera(overview))
            ui.Button("Jaw close-up", clicked_fn=lambda: camera(close))

    def pump(duration=0.):
        end = time.monotonic()+duration
        v.sim.render()
        v.app.update()
        while time.monotonic() < end and v.app.is_running():
            v.app.update()
            time.sleep(.008)

    def save():
        path.write_text(json.dumps(results, indent=2), encoding="utf-8")

    def approach():
        restart(v, None)
        v.STUB.yaw_follow = False
        v.reset_trial()
        camera(overview)
        event_text.text = "Overview | Playback sped up between contact events"
        phase.text = "Approach | Starting at the reset pose"
        pump(.8)
        root_start = v.read_state()[0].copy()
        errors = []
        prior_phase = ""
        for row in trajectory:
            if not v.app.is_running():
                return
            tag = row["phase"]
            if tag != prior_phase:
                if tag in ("initial_approach", "close"):
                    camera((obj+[.42, -.59, .26], obj+[-.09, 0, .08]) if tag != "close" else close)
                prior_phase = tag
            v.flight.ref[:] = row["ref"]
            if tag == "close":
                v.guard.enabled = True
                v.sink.command_angle(v.Q_PRE[:5], row["grip_cmd_rad"])
            else:
                v.sink.command(v.Q_PRE[:5], row["g"])
            v.apply_physics()
            errors.append(float(np.linalg.norm(v.read_state()[0]-row["root"])))
            if row["frame"] % (3 if tag == "close" else 12) == 0:
                phase.text = f"{tag.removeprefix('initial_').replace('_', ' ').title()} | {row['t']:.1f} sim s"
                f, m = v.contact_forces()
                force_text.text = f"Fixed {1000*f:.1f} mN | Moving {1000*m:.1f} mN"
                pump(.055 if tag == "close" else .028)
        root = v.read_state()[0]
        results["approach"] = dict(frames=len(trajectory), root_travel_m=float(np.linalg.norm(root-root_start)),
                                   root_trace_max_error_m=max(errors))
        save()

    def contact(dose):
        restart(v, None)
        v.STUB.yaw_follow = False
        v.flight.yaw_des = float(Rotation.from_quat(capture["before"]["root"][3:7]).as_euler("xyz")[2])
        v.flight.yaw_init_done = True
        v.flight.yaw_rate_cmd = v.flight.yaw_rate_des = 0.
        views = contact_views(v)
        camera(close)
        title.text = f"90-degree mount | Load {dose:+.3f} N"
        event_text.text = "30 physics frames | Slow motion | Measured PhysX forces"
        measured = []

        def show(k):
            if not v.app.is_running():
                return
            force = v.contact_forces()
            gap = contacts(v, views)["moving"]
            closest = min((p["separation_m"] for p in gap), default=float("nan"))*1e6
            if k >= 1:
                measured.append(force)
            clocks = force_clocks(measured, 30)
            event = ("Dual contact confirmed" if clocks["capture"] is not None else
                     "Moving finger unloaded" if clocks["loss"] is not None and clocks["recontact"] is None else
                     "Moving finger recontact" if clocks["recontact"] is not None else "First touch")
            phase.text = f"{event} | Frame {k}/30 | {1000*k*v.DT:.0f} sim ms"
            force_text.text = f"Fixed {1000*force[0]:.1f} mN | Moving {1000*force[1]:.1f} mN | Gap {closest:.0f} um"
            pump(.19)

        replay = trial(v, capture, "underactuated", dose, views, show, detailed=True, frames=30)
        clocks = force_clocks([r["force_N"] for r in replay["rows"] if not r["aborted"]], 30)
        results["replays"][f"{dose:+.3f}"] = dict(**clocks, match=replay["match"], aborted=replay["aborted"])
        phase.text = ("Captured | Dual contact confirmed" if clocks["capture"] is not None
                      else "No capture | Dual contact not confirmed")
        event_text.text = f"Loss {clocks['loss']} | Recontact {clocks['recontact']} | Capture {clocks['capture']}"
        v.sim.pause()
        timeline.pause()
        save()
        pump(1.)

    def full():
        title.text = "90-degree mount | Recorded approach"
        approach()
        if v.app.is_running():
            contact(LOADS[1])
        if v.app.is_running():
            contact(LOADS[0])
            event_text.text = "Both outcomes reviewed | Replay either load with the buttons"

    try:
        full()
        end = time.monotonic()+600
        while v.app.is_running() and time.monotonic() < end:
            if queue:
                selection = queue.pop(0)
                full() if selection == "full" else contact(selection)
                end = time.monotonic()+600
            if timeline.is_playing():
                timeline.pause()
            v.app.update()
            time.sleep(.01)
    finally:
        v.app.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("source", type=Path)
    parser.add_argument("out", type=Path)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)
    run(args.source.resolve(), args.out.resolve())
