"""阶段 3 · three.js 只读查看器桥（UDP 收 → HTTP 供页面轮询）.

浏览器不能直接收 UDP，所以桥接进程做两件事：
1) 绑定一个 UDP 端口，只**收** Isaac 发来的只读状态（从不回发、不碰控制）；
2) 起一个本地 HTTP 服务，静态供 `results/r3_frontend_threejs/`，并把最新状态放在 `/state`。

用法::

    python r3_frontend_bridge.py --udp-port 47800 --http-port 8099
    # 浏览器打开 http://127.0.0.1:8099/

只读保证：无任何控制/资产写接口；UDP 侧只有 recvfrom；HTTP 侧只读 + JSON 快照。
"""

from __future__ import annotations

import argparse
import json
import socket
import threading
import time
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

ROOT_DEFAULT = Path(__file__).resolve().parent / "results" / "r3_frontend_threejs"


class StateStore:
    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._latest = None
        self._packets = 0
        self._bad = 0
        self._last_seq = None
        self._last_udp_t = None
        self._rate_marks: list[float] = []

    def push(self, payload: dict) -> None:
        now = time.monotonic()
        with self._lock:
            self._latest = payload
            self._packets += 1
            seq = payload.get("seq")
            if isinstance(seq, int):
                self._last_seq = seq
            self._last_udp_t = now
            self._rate_marks.append(now)
            cutoff = now - 5.0
            self._rate_marks = [t for t in self._rate_marks if t >= cutoff]

    def bad(self) -> None:
        with self._lock:
            self._bad += 1

    def snapshot(self) -> dict:
        now = time.monotonic()
        with self._lock:
            rate = 0.0
            if len(self._rate_marks) >= 2:
                span = self._rate_marks[-1] - self._rate_marks[0]
                if span > 0:
                    rate = (len(self._rate_marks) - 1) / span
            age = None if self._last_udp_t is None else round(now - self._last_udp_t, 3)
            return {
                "ok": True,
                "state": self._latest,
                "stats": {
                    "packets": self._packets,
                    "bad": self._bad,
                    "last_seq": self._last_seq,
                    "age_s": age,
                    "rate_hz_5s": round(rate, 2),
                },
            }


def udp_loop(store: StateStore, port: int, stop: threading.Event) -> None:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 16)
    sock.bind(("0.0.0.0", port))
    sock.settimeout(0.5)
    print(f"[bridge] UDP 监听 0.0.0.0:{port}（只收不发）", flush=True)
    while not stop.is_set():
        try:
            data, _peer = sock.recvfrom(65535)
        except socket.timeout:
            continue
        try:
            store.push(json.loads(data.decode("utf-8")))
        except (UnicodeDecodeError, json.JSONDecodeError):
            store.bad()
    sock.close()


class Handler(SimpleHTTPRequestHandler):
    store: StateStore | None = None

    def log_message(self, fmt, *args):  # 静默常规访问日志
        pass

    def do_GET(self):  # noqa: N802
        if self.path.split("?")[0] == "/state":
            body = json.dumps(self.store.snapshot(), ensure_ascii=False).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)
            return
        return super().do_GET()


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--udp-port", type=int, default=47800)
    ap.add_argument("--http-port", type=int, default=8099)
    ap.add_argument("--root", default=str(ROOT_DEFAULT))
    args = ap.parse_args()

    root = Path(args.root)
    if not (root / "index.html").exists():
        raise SystemExit(f"root 下没有 index.html: {root}")

    store = StateStore()
    stop = threading.Event()
    threading.Thread(target=udp_loop, args=(store, args.udp_port, stop), daemon=True).start()

    Handler.store = store
    handler = lambda *a, **kw: Handler(*a, directory=str(root), **kw)  # noqa: E731
    httpd = ThreadingHTTPServer(("127.0.0.1", args.http_port), handler)
    print(f"[bridge] 打开 http://127.0.0.1:{args.http_port}/", flush=True)
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        httpd.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
