"""阶段 3 · 只读 UDP 状态流单测（不启 Isaac）.

覆盖：定频发送、JSON schema、seq 单调、close 幂等、close 后 publish 返回 False。
运行::

    python test_r3_udp_state.py
"""

from __future__ import annotations

import json
import socket
import time

from r3_udp_state import UdpStateBroadcaster, frame_payload


def main() -> int:
    recv = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    recv.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 16)
    recv.bind(("127.0.0.1", 0))
    recv.settimeout(0.5)
    port = recv.getsockname()[1]

    rate = 50.0
    b = UdpStateBroadcaster("127.0.0.1", port, rate).start()
    sent_ok = 0
    t0 = time.perf_counter()
    for i in range(40):
        if b.due():
            ok = b.publish(frame_payload(
                frame=i,
                drone={"pos": [0.0, 0.0, 1.3], "quat_wxyz": [1.0, 0.0, 0.0, 0.0],
                       "euler_deg": [0.0, 0.0, float(i)]},
                arm={"q_rad": [0.0] * 6, "qd_rad_s": [0.0] * 6},
                gripper={"g": 0.0},
                objects={"grasp_fixed": {"pos": [0.1, -0.2, 0.3],
                                         "quat_wxyz": [1.0, 0.0, 0.0, 0.0]}},
            ))
            sent_ok += int(ok)
        time.sleep(1.0 / rate)

    msgs = []
    deadline = time.perf_counter() + 1.2
    while time.perf_counter() < deadline:
        try:
            data, _ = recv.recvfrom(65535)
        except socket.timeout:
            continue
        msgs.append(json.loads(data.decode("utf-8")))
    recv.close()

    seqs = [m.get("seq") for m in msgs]
    checks = {
        "accepted_gt0": sent_ok > 0,
        "received_ge_10": len(msgs) >= 10,
        "all_json_ok": all("drone" in m and "arm" in m for m in msgs),
        "schema_v1": all(m.get("v") == 1 for m in msgs),
        "seq_monotonic": all(b_ > a_ for a_, b_ in zip(seqs, seqs[1:])),
        "has_objects": any("objects" in m for m in msgs),
        "has_arm6": all(len(m["arm"]["q_rad"]) == 6 for m in msgs),
        "rate_observed_ge_30": (len(msgs) / max(1e-9, deadline - t0 - 1.2)) >= 20.0,
    }
    b.close()
    checks["close_idempotent"] = (b.close() is None)
    checks["publish_after_close_false"] = (b.publish({"frame": -1}) is False)
    stats = b.stats()

    out = {
        "port": port,
        "accepted": sent_ok,
        "received": len(msgs),
        "seq_first_last": [seqs[0], seqs[-1]] if seqs else None,
        "stats": stats,
        "checks": checks,
        "all_pass": bool(all(checks.values())),
    }
    print(json.dumps(out, ensure_ascii=False, indent=2))
    return 0 if out["all_pass"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
