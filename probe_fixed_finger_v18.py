"""Construct known finger contacts using the unmodified v18 scene."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np
import torch


def run(out, visible):
    sys.argv = [sys.argv[0], "--out", str(out), "--tag", "finger_control"]
    if not visible:
        sys.argv.append("--headless")
    import auto_skill_v18 as v18

    try:
        cases = {}
        for case in ("clear", "fixed", "moving"):
            v18.reset_trial()
            for _ in range(180):
                v18.sink.command(v18.Q_PRE, .95)
                v18.apply_physics()

            pose = v18.tool_pose()
            fixed, moving = pose["surfaces"]
            radius = v18.PAYLOAD_SIZE / 2
            normal = pose["rf"][:, 0]
            direction = {"clear": 0, "fixed": -1, "moving": 1}[case]
            if case == "clear":
                center = (fixed + moving) / 2
            elif case == "fixed":
                center = fixed + radius + .0008
            else:
                center = moving - radius - .0008
            position = pose["pf"] + pose["rf"] @ [center, 0., -v18.GRIP_DEPTH]
            quat = v18.robot.data.body_quat_w.torch[0, v18.FIXED_BODY].numpy()
            velocity = normal * (.12 * direction)
            v18.payload.write_root_pose_to_sim(
                torch.tensor(np.r_[position, quat][None], dtype=torch.float32))
            v18.payload.write_root_velocity_to_sim(
                torch.tensor(np.r_[velocity, np.zeros(3)][None], dtype=torch.float32))
            if visible:
                v18.sim.set_camera_view(position + [.24, .22, .16], position)
            rows = []
            for step in range(1, 9):
                v18.apply_physics()
                measured = v18.payload.data.root_lin_vel_w.torch[0].numpy()
                free = velocity + np.array([0., 0., -9.81 * v18.DT * step])
                rows.append(dict(step=step, forces_N=v18.contact_forces(),
                                 position_m=v18.payload_pos().tolist(),
                                 velocity_m_s=measured.tolist(),
                                 impact_deceleration_m_s=float(direction * (free-measured) @ normal)))
            peak = np.max([row["forces_N"] for row in rows], axis=0)
            decel = max(row["impact_deceleration_m_s"] for row in rows)
            passed = bool(max(peak) < .01 if case == "clear" else
                          peak[0 if case == "fixed" else 1] > .01 and decel >= .02)
            cases[case] = dict(pass_control=passed, peak_N=peak.tolist(),
                               impact_deceleration_m_s=decel,
                               normal=normal.tolist(), rows=rows)
            print(case, passed, peak, decel, flush=True)
            (out / "controls.json").write_text(json.dumps(cases, indent=2), encoding="utf-8")
        if visible:
            import time
            deadline = time.monotonic() + 180
            while v18.app.is_running() and time.monotonic() < deadline:
                v18.app.update()
        return all(case["pass_control"] for case in cases.values())
    finally:
        v18.app.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--visible", action="store_true")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)
    sys.exit(0 if run(args.out.resolve(), args.visible) else 1)
