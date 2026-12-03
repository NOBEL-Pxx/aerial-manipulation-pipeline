"""Recompute v18 closure eligibility and a planar fixed-finger gap proxy."""
import itertools
import json
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1] / "results" / "auto_skill_v18"


def load(name):
    return [json.loads(line) for line in (ROOT / name).read_text(
        encoding="utf-8-sig").splitlines() if line]


def rotation_xyzw(quaternion):
    x, y, z, w = np.asarray(quaternion) / np.linalg.norm(quaternion)
    return np.array([
        [1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w)],
        [2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w)],
        [2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)],
    ])


def clearance_proxy(row):
    # Both tool points share local y/z, so their difference is collinear
    # with the closing axis. The sign is immaterial to cube support.
    axis = np.asarray(row["tool_world_xyz"]) - row["grip_world_xyz"]
    norm = np.linalg.norm(axis)
    if norm < .001:
        raise ValueError("Closing axis reconstruction is ill-conditioned")
    support_mm = 15 * np.abs(rotation_xyzw(row["obj_quat_xyzw"]).T
                             @ (axis / norm)).sum()
    return row["gap_fixed_mm"] - support_mm, support_mm, norm * 1000


def main():
    track = load("payload_track_v18block.jsonl")
    close = [row for row in load("phase_v18block.jsonl") if "grip_g" in row]
    episodes = [list(rows) for phase, rows in itertools.groupby(
        track, key=lambda row: row["phase"]) if phase == "S4"]
    total = sum(map(len, episodes))
    assert total == len(close) and len(episodes) == 4
    offset = 0
    for index, episode in enumerate(episodes, 1):
        rows = close[offset:offset + len(episode)]
        assert [row["frame"] for row in rows] == list(range(1, len(rows) + 1))
        for logged, control in zip(episode, rows):
            assert abs(logged["gap_fixed_mm"] - 1000 * control["gap_f"]) < .006
            assert abs(logged["gap_moving_mm"] - 1000 * control["gap_m"]) < .006
            assert abs(logged["q_gripper"] - control["q"][5]) < 1.1e-5
        offset += len(rows)
        first, last = episode[0], episode[-1]
        eligible = sum(
            row["gap_f"] is not None and row["gap_m"] is not None
            and 0 < row["gap_f"] < .001 and 0 < row["gap_m"] < .001
            for row in rows
        )
        widths = [row["gap_fixed_mm"] + row["gap_moving_mm"] for row in episode]
        distance = 1000 * np.linalg.norm(
            np.asarray(first["obj_pos_xyz"]) - first["grip_world_xyz"])
        print(f"S4 #{index}: frames {first['frame']}-{last['frame']}, "
              f"gap gate {eligible}/{len(rows)}, g={sorted({row['grip_g'] for row in rows})}, "
              f"width {min(widths):.3f}..{max(widths):.3f} mm, "
              f"entry object-center distance {distance:.3f} mm")
        if index == 1:
            proxies = np.array([clearance_proxy(row) for row in episode])
            print("  fixed-face clearance proxy, cube support, tool-grip separation [mm]")
            print("  entry", proxies[0].round(3), "min", proxies.min(0).round(3),
                  "max", proxies.max(0).round(3))
            print("  fixed force peak", max(row["force_fixed_N"] for row in episode),
                  "N; joint angle start/end", first["q_gripper"], last["q_gripper"])


if __name__ == "__main__":
    main()
