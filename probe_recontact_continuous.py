"""Record pre-step inputs for all negative-load replays, with no onset selection."""

import argparse
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation

from compare_first_touch_bases import trial
from first_touch_v18 import contact_views
from probe_recontact_impulse import model, state
from replay_contact_event_window import SETTINGS, restart


def run(source, out, setting):
    source, out = source.resolve(), out.resolve()
    scores_file = source/"scores.json"
    scores = json.loads(scores_file.read_bytes())
    manifest = json.loads((source/"replays"/setting/"manifest.json").read_bytes())
    out.mkdir(parents=True, exist_ok=False)
    sys.argv = [sys.argv[0], "--out", str(out), "--tag", "continuous_recontact", "--headless"]
    import auto_skill_v18 as v

    try:
        v.STUB.yaw_follow = False
        for group, sha in manifest["accepted_approach_sha256"].items():
            raw = (source/group/"summary.json").read_bytes()
            if hashlib.sha256(raw).hexdigest() != sha:
                raise RuntimeError(f"Changed capture {group}")
            capture = json.loads(raw)["first_touch_capture"]
            for dose in (d for d in manifest["doses_N"] if d < 0):
                restart(v, SETTINGS[setting])
                v.flight.yaw_des = float(Rotation.from_quat(capture["before"]["root"][3:7])
                                         .as_euler("xyz")[2])
                v.flight.yaw_init_done = True
                v.flight.yaw_rate_cmd = v.flight.yaw_rate_des = 0.
                views = contact_views(v)
                frames = []
                axis = None

                def observe(scene, k, _contact):
                    nonlocal axis
                    if k == 0:
                        axis = scene.tool_pose()["rf"][:, 0].copy()
                        axis[2] = 0.
                        axis /= np.linalg.norm(axis)

                def observe_input(scene, k):
                    if k == 0:
                        return
                    pre = state(scene)
                    force, torque, world = scene.robot.permanent_wrench_composer.get_forces_and_torques()
                    rotation = np.eye(3) if world else scene.rotation(np.asarray(pre["root"][3:7]))
                    frames.append(dict(frame=k, pre=pre, model=model(scene), target=scene.sink.last.tolist(),
                        base_wrench_world=np.r_[rotation@force.numpy()[0, 0],
                                                rotation@torque.numpy()[0, 0]].tolist(),
                        payload_force_world=(dose*axis).tolist()))

                result = trial(v, capture, "underactuated", dose, views, observe=observe,
                               observe_input=observe_input, frames=30)
                expected = next(r for r in scores["episodes"] if (r["group"], r["load_N"]) == (group, dose))
                if not result["match"]["valid"] or result["aborted"] or len(frames) != 30:
                    raise RuntimeError(f"Unmatched replay {group} {dose}")
                if not np.allclose([r["force_N"] for r in result["rows"]], expected["physx_N"][setting],
                                   atol=1e-5, rtol=0.):
                    raise RuntimeError(f"Replay diverged from archived forces {group} {dose}")
                (out/f"{group}_{dose:+.3f}.json").write_text(
                    json.dumps(dict(group=group, dose=dose, dt=v.DT, frames=frames), separators=(",", ":")),
                    encoding="utf-8")
                print(setting, group, dose, len(frames), flush=True)
        (out/"manifest.json").write_text(json.dumps(dict(setting=setting,
            scores_sha256=hashlib.sha256(scores_file.read_bytes()).hexdigest())), encoding="utf-8")
    finally:
        v.app.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("source", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("setting", choices=SETTINGS)
    args = parser.parse_args()
    run(args.source, args.out, args.setting)
