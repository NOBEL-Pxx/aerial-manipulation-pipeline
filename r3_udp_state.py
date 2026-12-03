"""阶段 3 · Isaac 侧只读 UDP 状态流（只发不收，不写回控制）.

设计约束
- 只发：socket 只 `sendto`，从不 `recv`/`bind` 监听；对端（Unity/three.js）只读。
- 不碰控制：本类只被仿真循环调用 `publish()` 传只读快照；不调用任何控制器/资产写接口。
- 定频：仿真循环用 `due()` 节流采样，发送线程按固定周期广播"最新一帧"，仿真卡顿不改变线速率。
- 异常隔离：编码/发送失败只累计错误，不抛回仿真循环（连续失败超阈值自动停）。
- 坐标：Isaac 世界系（本阶段校园 USD 为局部 ENU：+X 东、+Y 北、+Z 上）。
  Unity 消费端映射 `(x, z, y)`；three.js(Y-up) 用 `(x, z, -y)`，见 README。

载荷（v1，UTF-8 JSON，单包 < 1 KB）::

    {"v":1,"seq":N,"t":<perf_counter>,"frame":N,
     "drone":{"pos":[x,y,z],"quat_wxyz":[w,x,y,z],"euler_deg":[r,p,y]},
     "arm":{"q_rad":[6],"qd_rad_s":[6]},
     "gripper":{"g":0.0},
     "objects":{"grasp_fixed":{"pos":[..],"quat_wxyz":[..]}, ...}}
"""

from __future__ import annotations

import atexit
import json
import socket
import threading
import time


class UdpStateBroadcaster:
    """定频 UDP 广播器：仿真侧 publish() 只写"最新状态"槽位，线程侧只负责 sendto。"""

    def __init__(self, host: str, port: int, rate_hz: float = 30.0,
                 max_consecutive_errors: int = 50):
        self.host = str(host)
        self.port = int(port)
        self.rate_hz = float(rate_hz)
        self.interval = 1.0 / max(1e-3, self.rate_hz)
        self.max_consecutive_errors = int(max_consecutive_errors)

        self._lock = threading.Lock()
        self._latest = None
        self._accepted = 0
        self._sent = 0
        self._errors = 0
        self._consec_errors = 0
        self._next_due = 0.0
        self._stop = threading.Event()
        self._thread = None
        self._sock = None
        self._closed = False

    # ---------------------------------------------------------------- 仿真侧
    def due(self, now: float | None = None) -> bool:
        """仿真循环每帧调用；到点返回 True（仅此情况下才构造快照，省 GPU 同步）。"""
        now = time.perf_counter() if now is None else now
        return now >= self._next_due

    def publish(self, payload: dict, now: float | None = None) -> bool:
        now = time.perf_counter() if now is None else now
        if self._closed:
            return False
        payload = dict(payload)
        if not payload.get("seq"):
            payload["seq"] = self._accepted + 1
        try:
            encoded = json.dumps(payload, separators=(",", ":"), ensure_ascii=False).encode("utf-8")
        except (TypeError, ValueError):
            with self._lock:
                self._errors += 1
            return False
        with self._lock:
            self._latest = encoded
            self._accepted += 1
        self._next_due = now + self.interval
        return True

    def advance(self, now: float | None = None) -> None:
        """快照构造失败时推进节流门，避免每帧重试/刷日志。"""
        now = time.perf_counter() if now is None else now
        self._next_due = now + self.interval

    # ---------------------------------------------------------------- 线程侧
    def start(self) -> "UdpStateBroadcaster":
        if self._thread is not None:
            return self
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 1 << 16)
        self._sock.setblocking(True)
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="r3-udp-state", daemon=True)
        self._thread.start()
        atexit.register(self.close)
        return self

    def _run(self) -> None:
        next_send = time.perf_counter()
        while not self._stop.is_set():
            next_send += self.interval
            delay = next_send - time.perf_counter()
            if delay > 0.0:
                time.sleep(delay)
            else:
                next_send = time.perf_counter()
            with self._lock:
                encoded = self._latest
                self._latest = None
            if encoded is None:
                continue
            try:
                self._sock.sendto(encoded, (self.host, self.port))
                with self._lock:
                    self._sent += 1
                    self._consec_errors = 0
            except OSError:
                with self._lock:
                    self._errors += 1
                    self._consec_errors += 1
                    stop = self._consec_errors >= self.max_consecutive_errors
                if stop:
                    self._stop.set()
                    break

    # ---------------------------------------------------------------- 收尾/统计
    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        self._stop.set()
        thread = self._thread
        if thread is not None and thread.is_alive():
            thread.join(timeout=0.5)
        if self._sock is not None:
            try:
                self._sock.close()
            except OSError:
                pass
            self._sock = None

    def stats(self) -> dict:
        with self._lock:
            return {"host": self.host, "port": self.port, "rate_hz": self.rate_hz,
                    "accepted": self._accepted, "sent": self._sent,
                    "errors": self._errors, "closed": self._closed}


def frame_payload(*, seq: int = 0, frame: int, drone: dict, arm: dict,
                  gripper: dict | None = None, objects: dict | None = None) -> dict:
    """组装 v1 载荷（不依赖 Isaac；便于单测与消费端对齐 schema）。"""
    payload = {
        "v": 1,
        "seq": int(seq),
        "t": time.perf_counter(),
        "frame": int(frame),
        "drone": drone,
        "arm": arm,
    }
    if gripper is not None:
        payload["gripper"] = gripper
    if objects:
        payload["objects"] = objects
    return payload
