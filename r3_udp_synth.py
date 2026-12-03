"""阶段 3 · 合成 UDP 状态发送器（前端联调用，不连 Isaac）.

按 r3_udp_state.py v1 schema 发假状态：机体绕圈 + 高度起伏 + 6 关节扫动 + payload 跟随，
用于在没有 Isaac 的情况下验证 three.js / Unity 前端。只发不收，不参与任何控制。

用法::

    python r3_udp_synth.py --addr 127.0.0.1:47800 --hz 30 --secs 600
"""

from __future__ import annotations

import argparse
import json
import math
import socket
import time


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--addr", default="127.0.0.1:47800")
    ap.add_argument("--hz", type=float, default=30.0)
    ap.add_argument("--secs", type=float, default=600.0)
    ap.add_argument("--radius", type=float, default=8.0)
    args = ap.parse_args()

    host, _, port_s = args.addr.rpartition(":")
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    period = 1.0 / max(0.1, args.hz)
    t0 = time.perf_counter()
    seq = 0
    while time.perf_counter() - t0 < args.secs:
        t = time.perf_counter() - t0
        seq += 1
        E = args.radius * math.cos(0.35 * t)
        N = args.radius * math.sin(0.35 * t)
        U = 1.3 + 0.35 * math.sin(0.6 * t)
        yaw = math.degrees(0.35 * t + math.pi / 2)
        q = [0.0] * 6
        for i in range(6):
            q[i] = 0.45 * math.sin(0.9 * t + i * 0.6)
        payload = {"pos": [E + 0.05, N, U - 0.25], "quat_wxyz": [1.0, 0.0, 0.0, 0.0]}
        msg = {
            "v": 1,
            "seq": seq,
            "t": time.perf_counter(),
            "frame": seq * 2,
            "drone": {
                "pos": [E, N, U],
                "quat_wxyz": [math.cos(math.radians(yaw) / 2), 0.0, 0.0, math.sin(math.radians(yaw) / 2)],
                "euler_deg": [0.0, 0.0, yaw],
            },
            "arm": {"q_rad": q, "qd_rad_s": [0.0] * 6},
            "gripper": {"g": 0.5 + 0.5 * math.sin(0.7 * t)},
            "objects": {"payload": payload},
        }
        sock.sendto(json.dumps(msg, separators=(",", ":")).encode("utf-8"), (host, int(port_s)))
        time.sleep(period)
    sock.close()
    print(f"sent {seq} packets to {args.addr}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
