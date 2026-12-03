"""阶段 3 · 只读 UDP 状态流接收端（调试/联调用，不发送任何东西）.

用法::

    python r3_udp_listen.py --addr 127.0.0.1:47800 --secs 10 --out recv.jsonl

输出：收到包数、线速率、seq 连续性、首末样本摘要；可选逐包写 JSONL。
Unity / three.js 侧按同一 schema 解析（见 r3_udp_state.py 模块 docstring）。
"""

from __future__ import annotations

import argparse
import json
import socket
import time
from pathlib import Path


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--addr", default="127.0.0.1:47800")
    ap.add_argument("--secs", type=float, default=10.0)
    ap.add_argument("--out", default="")
    args = ap.parse_args()

    host, _, port_s = args.addr.rpartition(":")
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 16)
    sock.bind((host, int(port_s)))
    sock.settimeout(0.5)

    t0 = time.perf_counter()
    n = 0
    bad = 0
    last_seq = None
    gaps = 0
    first = None
    last = None
    fh = open(args.out, "w", encoding="utf-8") if args.out else None
    try:
        while time.perf_counter() - t0 < args.secs:
            try:
                data, _peer = sock.recvfrom(65535)
            except socket.timeout:
                continue
            n += 1
            try:
                msg = json.loads(data.decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError):
                bad += 1
                continue
            seq = msg.get("seq")
            if last_seq is not None and isinstance(seq, int) and seq > last_seq + 1:
                gaps += 1
            if isinstance(seq, int):
                last_seq = seq
            if first is None:
                first = msg
            last = msg
            if fh is not None:
                fh.write(json.dumps(msg, ensure_ascii=False) + "\n")
    finally:
        if fh is not None:
            fh.close()
        sock.close()

    elapsed = time.perf_counter() - t0
    out = {
        "addr": args.addr,
        "elapsed_s": round(elapsed, 3),
        "packets": n,
        "bad_json": bad,
        "rate_hz_observed": round(n / elapsed, 2) if elapsed > 0 else 0.0,
        "seq_gaps": gaps,
        "last_seq": last_seq,
        "first_keys": sorted(first.keys()) if first else [],
        "first_drone": first.get("drone") if first else None,
        "last_frame": (last or {}).get("frame"),
    }
    print(json.dumps(out, ensure_ascii=False, indent=2))
    return 0 if n > 0 and bad == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
