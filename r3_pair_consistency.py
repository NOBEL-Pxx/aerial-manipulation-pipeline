"""阶段 3 · 配对一致性：Isaac 侧同一帧的 payload 真值 vs UDP 侧收到的值.

两种模式
1. 采集（默认）：绑随机 UDP 端口 → 起 teleop（headless，同 seed，带 `--r3-udp-addr` 与
   `--r3-state-log`）→ 逐包记录到达时刻；teleop 每次发布时把「即将发的快照」与「同帧独立再读的
   payload 真值」写一行 JSONL；结束后按 `frame` 配对并出 `result.json`。
2. 复核（`--compare-only`）：不启 Isaac，用已有 `isaac_side.jsonl` / `udp_side.jsonl` 重算
   `result.json`（用于修指标公式，原始数据不变）。

可选 `--npz <data.npz>`：把 UDP 侧的 payload 位置与另一份 Isaac 逐帧表（`obj_x/y/z`，按行号=frame）
做交叉核对（同 seed 确定性重放；自动试 ±2 帧偏移并报最优）。

只读：脚本只收 UDP + 读日志；teleop 侧只发不收。不写回控制。
"""

from __future__ import annotations

import argparse
import json
import math
import socket
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

OUT_DEFAULT = Path(__file__).resolve().parent / "results" / "r3_pair_consistency"
POS_GATE_M = 1e-6      # JSON float64 往返应精确；给 1 µm 容差
QUAT_GATE_DEG = 1e-4   # 稳定公式下同值应为 0；给 0.0001° 容差（避免 acos 近 1 的数值噪声）


def quat_angle_deg(q1, q2) -> float:
    """数值稳定的四元数夹角：2·asin(||q1−q2||/2)，先对齐符号。"""
    a = np.array(q1, dtype=float)
    b = np.array(q2, dtype=float)
    a /= np.linalg.norm(a)
    b /= np.linalg.norm(b)
    if float(np.dot(a, b)) < 0.0:
        b = -b
    d = float(np.linalg.norm(a - b))
    d = min(2.0, max(0.0, d))
    return math.degrees(2.0 * math.asin(d / 2.0))


def load_jsonl(path: Path) -> list[dict]:
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines() if line.strip()]


def npz_cross_check(udp: list[dict], npz_path: Path) -> dict | None:
    """把 UDP 包的 payload 位置与 npz 的 obj_x/y/z（行号=frame）交叉核对，自动试帧偏移。"""
    z = np.load(npz_path, allow_pickle=True)
    cols = [str(c) for c in z["columns"]]
    idx = [cols.index(k) for k in ("obj_x", "obj_y", "obj_z")]
    obj = z["data"][:, idx]

    frames = np.array([int(m.get("frame", -1)) for m in udp], dtype=np.int64)
    poss = np.full((len(udp), 3), np.nan, dtype=float)
    for i, m in enumerate(udp):
        got = (m.get("objects") or {}).get("payload")
        if got is not None:
            poss[i] = got["pos"]
    valid = np.isfinite(poss).all(axis=1)

    best = None
    # 跨 run 的录制起点可能不同（例如 --grasp-output 的录制窗从抓取阶段开始），
    # 因此在 ±600 帧内搜索常数偏移；只接受「整段最优」的偏移，不做逐帧挑点。
    for offset in range(-600, 601):
        mapped = frames + offset
        mask = valid & (mapped >= 0) & (mapped < len(obj))
        if int(mask.sum()) < 200:
            continue
        d = poss[mask] - obj[mapped[mask]]
        cand = {
            "offset_frames": offset,
            "n": int(mask.sum()),
            "max_abs_per_axis_m": [float(np.abs(d[:, i]).max()) for i in range(3)],
            "max_norm_m": float(np.linalg.norm(d, axis=1).max()),
            "rms_norm_m": float(np.sqrt((d ** 2).sum(axis=1).mean())),
        }
        if best is None or cand["max_norm_m"] < best["max_norm_m"]:
            best = cand
    if best is not None:
        best["npz"] = str(npz_path)
        best["note"] = "跨 run 交叉核对（同 seed 确定性重放）；offset 为 UDP frame + offset = npz 行号，整段搜索最优"
    return best


def build_result(*, seed: int, isaac: list[dict], received: list[dict],
                 paths: dict, elapsed: float, npz_path: Path | None) -> dict:
    by_frame = {}
    for rec in isaac:
        by_frame.setdefault(int(rec["frame"]), rec)

    matched = 0
    dpos, dquat, pub_to_log, latency = [], [], [], []
    details = []
    unmatched = 0
    for m in received:
        fr = int(m.get("frame", -1))
        rec = by_frame.get(fr)
        truth = (rec or {}).get("payload_truth")
        got = (m.get("objects") or {}).get("payload")
        if rec is None or not truth or not got:
            unmatched += 1
            continue
        dp = np.array(got["pos"], dtype=float) - np.array(truth["pos"], dtype=float)
        dpos.append(dp)
        dquat.append(quat_angle_deg(got["quat_wxyz"], truth["quat_wxyz"]))
        pub_to_log.append(float(rec["log_t"]) - float(m["t"]))
        latency.append(float(m["_arrival"]) - float(m["t"]))
        matched += 1
        if len(details) < 12:
            details.append({
                "frame": fr, "seq": m.get("seq"),
                "delta_xyz": [float(v) for v in dp],
                "delta_norm": float(np.linalg.norm(dp)),
                "quat_angle_deg": float(dquat[-1]),
                "one_way_latency_ms": float(latency[-1] * 1000.0),
            })

    dpos_arr = np.array(dpos) if dpos else np.zeros((0, 3))
    published = len(by_frame)
    res = {
        "task": "stage3 paired consistency: Isaac payload truth vs UDP-received payload (same frame)",
        "method": "teleop --r3-state-log（同帧独立读真值） + UDP 接收端逐包记录；按 frame 配对",
        "seed": seed,
        "run": paths | {"wall_elapsed_s": round(elapsed, 2)},
        "counts": {
            "isaac_published_frames": published,
            "udp_received_packets": len(received),
            "udp_distinct_frames": len({int(m.get("frame", -1)) for m in received}),
            "matched": matched,
            "unmatched_received": unmatched,
            "isaac_not_received": published - matched,
        },
        "payload_position_delta_m": {
            "n": int(len(dpos_arr)),
            "max_abs_per_axis": [float(np.abs(dpos_arr[:, i]).max()) if len(dpos_arr) else None for i in range(3)],
            "rms_per_axis": [float(np.sqrt((dpos_arr[:, i] ** 2).mean())) if len(dpos_arr) else None for i in range(3)],
            "max_norm": float(np.linalg.norm(dpos_arr, axis=1).max()) if len(dpos_arr) else None,
            "rms_norm": float(np.sqrt((dpos_arr ** 2).sum(axis=1).mean())) if len(dpos_arr) else None,
        },
        "payload_quat_delta_deg": {
            "max": float(max(dquat)) if dquat else None,
            "rms": float(np.sqrt(np.mean(np.square(dquat)))) if dquat else None,
            "formula": "2·asin(||q1−q2||/2)（数值稳定版）",
        },
        "timing": {
            "log_vs_send_ms": {
                "max_abs": float(np.max(np.abs(pub_to_log)) * 1000.0) if pub_to_log else None,
                "note": "log_t − 载荷 t（同进程 perf_counter，应≈0；为发布前写日志的开销）",
            },
            "one_way_latency_ms": {
                "median": float(np.median(latency) * 1000.0) if latency else None,
                "p95": float(np.percentile(latency, 95) * 1000.0) if latency else None,
                "max": float(np.max(latency) * 1000.0) if latency else None,
                "note": "到达时刻 − 载荷 t；含发送线程按 1/hz 取「最新帧」的排队等待，非纯网络时延",
            },
        },
        "samples": details,
    }
    if npz_path is not None and npz_path.exists():
        res["cross_run_npz_check"] = npz_cross_check(received, npz_path)

    pos_ok = bool(len(dpos_arr) > 0 and float(np.abs(dpos_arr).max()) <= POS_GATE_M)
    quat_ok = bool(dquat and max(dquat) <= QUAT_GATE_DEG)
    cover_ok = bool(matched == published and unmatched == 0)
    res["decision"] = {
        "position_match": pos_ok,
        "quat_match": quat_ok,
        "frame_coverage_complete": cover_ok,
        "all_pass": bool(pos_ok and quat_ok and cover_ok),
        "gates": {"pos_abs_m": POS_GATE_M, "quat_deg": QUAT_GATE_DEG},
    }
    return res


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, default=1106)
    ap.add_argument("--python", default=sys.executable)
    ap.add_argument("--out-dir", default=str(OUT_DEFAULT))
    ap.add_argument("--extra-args", default="")
    ap.add_argument("--compare-only", action="store_true")
    ap.add_argument("--npz", default="")
    args = ap.parse_args()

    out = Path(args.out_dir)
    out.mkdir(parents=True, exist_ok=True)
    isaac_jsonl = out / "isaac_side.jsonl"
    udp_jsonl = out / "udp_side.jsonl"
    teleop_log = out / "teleop.log"
    npz_path = Path(args.npz) if args.npz else None

    if args.compare_only:
        if not (isaac_jsonl.exists() and udp_jsonl.exists()):
            raise SystemExit("--compare-only 需要已有 isaac_side.jsonl / udp_side.jsonl")
        isaac = load_jsonl(isaac_jsonl)
        received = load_jsonl(udp_jsonl)
        paths = {"teleop_log": str(teleop_log), "isaac_side_jsonl": str(isaac_jsonl),
                 "udp_side_jsonl": str(udp_jsonl), "recomputed": True}
        res = build_result(seed=args.seed, isaac=isaac, received=received,
                           paths=paths, elapsed=0.0, npz_path=npz_path)
        (out / "result.json").write_text(json.dumps(res, ensure_ascii=False, indent=2), encoding="utf-8")
        print(json.dumps(res["decision"], ensure_ascii=False), flush=True)
        print(json.dumps(res["payload_position_delta_m"], ensure_ascii=False), flush=True)
        print(json.dumps(res["payload_quat_delta_deg"], ensure_ascii=False), flush=True)
        if "cross_run_npz_check" in res:
            print(json.dumps(res["cross_run_npz_check"], ensure_ascii=False), flush=True)
        print(f"[pair] recomputed -> {out / 'result.json'}", flush=True)
        return 0 if res["decision"]["all_pass"] else 1

    for p in (isaac_jsonl, udp_jsonl, teleop_log):
        if p.exists():
            raise SystemExit(f"refuse overwrite: {p}")

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 20)
    sock.bind(("127.0.0.1", 0))
    sock.settimeout(0.5)
    port = sock.getsockname()[1]
    print(f"[pair] UDP 侧监听 127.0.0.1:{port}", flush=True)

    cmd = [args.python, "-u", "-X", "utf8", "teleop_m1.py", "--headless",
           "--physical-grasp", "--grasp-seed", str(args.seed),
           "--r3-udp-addr", f"127.0.0.1:{port}", "--r3-udp-hz", "30",
           "--r3-state-log", str(isaac_jsonl)]
    if args.extra_args:
        cmd += args.extra_args.split()
    print("[pair] start:", " ".join(cmd), flush=True)

    received: list[dict] = []
    t_start = time.perf_counter()
    with open(teleop_log, "w", encoding="utf-8") as log_fh:
        proc = subprocess.Popen(cmd, stdout=log_fh, stderr=subprocess.STDOUT)
        print(f"[pair] teleop pid={proc.pid}", flush=True)
        while proc.poll() is None:
            try:
                data, _ = sock.recvfrom(65535)
            except socket.timeout:
                continue
            arrival = time.perf_counter()
            try:
                msg = json.loads(data.decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError):
                continue
            msg["_arrival"] = arrival
            received.append(msg)
        end = time.perf_counter() + 1.5
        sock.settimeout(0.2)
        while time.perf_counter() < end:
            try:
                data, _ = sock.recvfrom(65535)
            except socket.timeout:
                continue
            arrival = time.perf_counter()
            try:
                msg = json.loads(data.decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError):
                continue
            msg["_arrival"] = arrival
            received.append(msg)
    sock.close()
    elapsed = time.perf_counter() - t_start

    with open(udp_jsonl, "w", encoding="utf-8") as fh:
        for m in received:
            fh.write(json.dumps(m, ensure_ascii=False) + "\n")

    isaac = load_jsonl(isaac_jsonl)
    paths = {"teleop_log": str(teleop_log), "isaac_side_jsonl": str(isaac_jsonl),
             "udp_side_jsonl": str(udp_jsonl), "recomputed": False}
    res = build_result(seed=args.seed, isaac=isaac, received=received,
                       paths=paths, elapsed=elapsed, npz_path=npz_path)
    (out / "result.json").write_text(json.dumps(res, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(res["decision"], ensure_ascii=False), flush=True)
    print(json.dumps(res["payload_position_delta_m"], ensure_ascii=False), flush=True)
    print(json.dumps(res["payload_quat_delta_deg"], ensure_ascii=False), flush=True)
    print(json.dumps(res["timing"], ensure_ascii=False), flush=True)
    print(f"[pair] result -> {out / 'result.json'}", flush=True)
    return 0 if res["decision"]["all_pass"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
