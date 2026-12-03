"""阶段 B · 同 seed 定帧 UDP 回放（只发 UDP，不启 Isaac、不碰控制、不写任何产物）.

用途：把一次已录制的只读状态流按固定帧重复发给前端，使 Unity 与 three.js **收到完全
相同的字节**，从而做同 seed、同帧、同机位对照。录制源本身已由 `r3_pair_consistency`
证明与 Isaac 同帧真值逐位一致（seed 1106，420 包）。

只读保证：本脚本只 `sendto` 到前端监听端口；不监听、不回读、不接触 Isaac 进程。

用法::

    # 把 seed-1106 录制的 frame 3284 以 30 Hz 重发 20 s（默认）
    python r3_udp_replay.py --addr 127.0.0.1:47800 --src results/r3_pair_consistency/udp_side.jsonl ^
        --frame 3284 --hz 30 --secs 20

    # 逐帧原速回放整段
    python r3_udp_replay.py --addr 127.0.0.1:47800 --src ... --all --hz 30

    # 只发一包（给抓包/调试用）
    python r3_udp_replay.py --addr 127.0.0.1:47800 --src ... --frame 3284 --once
"""

from __future__ import annotations

import argparse
import json
import socket
import time
from pathlib import Path


def load_rows(path: Path) -> list[dict]:
    rows = []
    with path.open("r", encoding="utf-8") as fh:
        for line in fh:
            line = line.strip()
            if not line:
                continue
            obj = json.loads(line)
            obj.pop("_arrival", None)  # 接收端注入的运行期字段，不属于 v1 schema
            rows.append(obj)
    return rows


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--addr", default="127.0.0.1:47800")
    ap.add_argument("--src", required=True)
    ap.add_argument("--frame", type=int, default=-1, help="固定重发该帧；-1 = 用最后一帧")
    ap.add_argument("--all", action="store_true", help="逐帧原速回放整段（忽略 --frame）")
    ap.add_argument("--once", action="store_true", help="只发一包")
    ap.add_argument("--hz", type=float, default=30.0)
    ap.add_argument("--secs", type=float, default=20.0)
    ap.add_argument("--seq-start", type=int, default=1)
    args = ap.parse_args()

    src = Path(args.src)
    rows = load_rows(src)
    if not rows:
        raise SystemExit(f"空录制：{src}")

    by_frame = {int(r.get("frame", -1)): r for r in rows}
    if args.all:
        chosen = rows
    else:
        frame = args.frame if args.frame >= 0 else int(rows[-1]["frame"])
        if frame not in by_frame:
            near = sorted(by_frame, key=lambda f: abs(f - frame))[:5]
            raise SystemExit(f"frame {frame} 不在录制里；最接近：{near}")
        chosen = [by_frame[frame]]

    host, _, port_s = args.addr.rpartition(":")
    port = int(port_s)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    period = 1.0 / max(0.1, args.hz)
    t0 = time.perf_counter()
    sent = 0
    seq = args.seq_start
    idx = 0
    while True:
        if not args.all and not args.once and time.perf_counter() - t0 >= args.secs:
            break
        row = dict(chosen[idx % len(chosen)])
        row["seq"] = seq
        row["t"] = time.perf_counter()
        data = json.dumps(row, separators=(",", ":"), ensure_ascii=False).encode("utf-8")
        sock.sendto(data, (host, port))
        sent += 1
        seq += 1
        idx += 1
        if args.once:
            break
        if args.all and idx >= len(chosen):
            break
        time.sleep(period)
    sock.close()
    print(f"[replay] sent {sent} packets to {args.addr} "
          f"(src={src.name}, frames={chosen[0].get('frame') if not args.all else 'all'}"
          f"{'..' + str(chosen[-1].get('frame')) if args.all else ''}, hz={args.hz})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
