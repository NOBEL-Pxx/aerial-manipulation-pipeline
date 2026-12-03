# -*- coding: utf-8 -*-
"""r3_hmi.py -- 阶段 A v2：Unity 键盘 -> Isaac 控制意图通道（接收端适配器）

protocol: results/r3_hmi_control_round2/protocol_v2.md
取代: results/r3_hmi_control_round1/r3_hmi.py (v1, sha256 0AEC5297...)

v2 修的 8 条（Judger 6 条 + 他注入新挖的 2 条 P0）:
  P0-1 超长 datagram 打死接收线程 -> recvfrom(65535) + 任何 OSError 都不退线程
  P0-2 范围 clamp 用开环自积分 -> 改用调用方传入的 Isaac 实测位姿
  J1   wire 键名唯一且严格小写，不做大小写折叠（"Space"/"UP" -> 整帧丢）
  J2   未知键 = 整帧丢弃（不做"去掉未知键继续"）
  J3   急停冻结结束后必须全松 或 显式 arm 才恢复（按住 W 不复走）
  J4   seq 带 session；session 变化 / 空闲 >1s / 发送端重启(seq 回 1) 三种重同步
  J5   畸形帧表：非 UTF-8 / 非 JSON / NaN·Inf / 缺字段 / 非 bool / >=4096B / 版本
  J6   只写 flight.ref[:]，判据代码路径零接触（见 protocol_v2 §9）

兼容性（为了让 Judger 的 hmi_probe.py 同一脚本可复算）:
  - 解析器同时接受 v=1（无 session，老帧）与 v=2（带 session）。v2 发送端必须发 v=2。
  - 保留 `_state` dict（drops / seq / recv / last_rx）与 `meta["freeze"]` 键名，
    与 v1 的探针取数口径一致。

用法（Isaac 侧）: python -X utf8 teleop_m1.py ... --r3-hmi
独立自测:        python -X utf8 r3_hmi.py --selftest --secs 24 --log <rx.log>
"""
import argparse
import json
import socket
import threading
import time

PORT = 47801
HOST = "127.0.0.1"          # v2: 默认只 bind 环回，比 v1 的 0.0.0.0 更紧
PROTO_V = 2
FPS = 30.0
DT = 1.0 / FPS              # 仅名义默认值；真实调用必须传实测 dt

MAX_BYTES = 4096
RECV_BUF = 65535            # 覆盖 UDP 最大载荷 65507，杜绝 WSAEMSGSIZE
V1_SESSION = "legacy-v1"

# ---- 限速 / 限加速度 / 限范围（protocol_v2 §7，写死）----
V_XY_MAX = 0.5              # m/s
V_Z_MAX = 0.3
YAW_MAX = 30.0              # deg/s
A_XY_MAX = 1.0              # m/s^2
A_Z_MAX = 0.6
A_YAW_MAX = 120.0           # deg/s^2
RANGE_XY = 3.0              # m（相对起点，按实测位姿判）
RANGE_Z = 1.5

STALE_MS = 300
SEQ_RESYNC_MS = 1000
ESTOP_FREEZE_MS = 1000

# 唯一 wire 键名（小写，无别名；protocol_v2 §3.1）
WIRE_KEYS = ("w", "a", "s", "d", "q", "e", "up", "down", "estop", "deadman", "arm")
MOTION_KEYS = ("w", "a", "s", "d", "q", "e", "up", "down")
WHITELIST = frozenset(WIRE_KEYS)
_DEG = 3.141592653589793 / 180.0


def _reject_constant(name):
    """json.loads 默认接受 NaN / Infinity / -Infinity 字面量；这里显式拒绝。"""
    raise ValueError("non-finite literal %r rejected" % name)


def parse_frame(data):
    """把一帧原始 bytes 解析成 (frame, None) 或 (None, drop_reason)。

    纯函数，不碰 socket / 状态，便于单测与注入。
    """
    if not isinstance(data, (bytes, bytearray)):
        return None, "bad_type"
    if len(data) >= MAX_BYTES:
        return None, "oversize"
    try:
        text = data.decode("utf-8")
    except UnicodeDecodeError:
        return None, "bad_utf8"
    try:
        msg = json.loads(text, parse_constant=_reject_constant)
    except Exception:                                   # noqa: BLE001
        return None, "bad_json"
    if not isinstance(msg, dict):
        return None, "not_object"
    ver = msg.get("v")
    if isinstance(ver, bool) or not isinstance(ver, int) or ver not in (1, PROTO_V):
        return None, "bad_version"
    seq = msg.get("seq")
    if isinstance(seq, bool) or not isinstance(seq, int) or not (0 <= seq <= 0xFFFFFFFF):
        return None, "bad_seq"
    ts_ms = msg.get("ts_ms")
    if isinstance(ts_ms, bool) or not isinstance(ts_ms, int):
        return None, "bad_ts"
    if ver == PROTO_V:
        session = msg.get("session")
        if not isinstance(session, str) or not session:
            return None, "bad_session"
    else:
        session = V1_SESSION
    keys = msg.get("keys")
    if not isinstance(keys, dict):
        return None, "bad_keys"
    unknown = [k for k in keys if k not in WHITELIST]
    if unknown:
        return None, "unknown_key:" + ",".join(sorted(unknown))
    clean = {}
    for name in WIRE_KEYS:
        val = keys.get(name, False)
        if not isinstance(val, bool):
            return None, "bad_value:" + name
        clean[name] = val
    return {"v": ver, "seq": seq, "ts_ms": ts_ms,
            "session": session, "keys": clean}, None


class HmiReceiver:
    """只在内部维护"意图 -> 位置 setpoint"。不 import 任何 Isaac/判据模块。"""

    def __init__(self, port=PORT, log_path=None, host=HOST, trace_path=None):
        self.port = port
        self.host = host
        self.log_path = log_path
        self.trace_path = trace_path
        self.sock = None
        self._lock = threading.RLock()
        # 与 v1 同名的兼容状态字典（Judger 探针直接读这三个键）
        self._state = {"drops": {}, "seq": -1, "recv": 0, "last_rx": 0.0,
                       "session": None, "keys": {k: False for k in WIRE_KEYS},
                       "clamps": 0}
        self._estop_latched = False
        self._estop_anchored = False
        self._estop_until = 0.0
        self._sp = {"vx": 0.0, "vy": 0.0, "vz": 0.0, "yaw_rate": 0.0}
        self._heading = 0.0
        self._off = [0.0, 0.0, 0.0]
        self._base = None
        self._stop = threading.Event()
        self._thr = None
        self._logf = (open(log_path, "a", encoding="utf-8", newline="\n")
                      if log_path else None)
        self._tracef = (open(trace_path, "w", encoding="utf-8", newline="\n")
                        if trace_path else None)

    # ---------------- 兼容访问器 ----------------
    @property
    def drops(self):
        return self._state["drops"]

    @property
    def clamps(self):
        return self._state["clamps"]

    @property
    def recv_count(self):
        return self._state["recv"]

    @property
    def estop_latched(self):
        return self._estop_latched

    # ---------------- 审计 ----------------
    def audit(self, **kw):
        if not self._logf:
            return
        kw["t"] = int(time.time() * 1000)
        self._logf.write(json.dumps(kw, ensure_ascii=False) + "\n")
        self._logf.flush()

    def _drop(self, reason, **kw):
        base = reason.split(":")[0]
        self._state["drops"][base] = self._state["drops"].get(base, 0) + 1
        self.audit(recv=False, drop=reason, **kw)

    # ---------------- 一帧的纯逻辑（无 socket，可单测）----------------
    def ingest(self, data, now_ms=None):
        """处理一帧原始 bytes。返回受帧或 None（丢弃）。"""
        if now_ms is None:
            now_ms = time.monotonic() * 1000.0
        frame, err = parse_frame(data)
        if err is not None:
            with self._lock:
                self._drop(err, size=len(data) if hasattr(data, "__len__") else -1)
            return None
        with self._lock:
            last_rx = self._state["last_rx"]
            last_seq = self._state["seq"]
            if frame["session"] != self._state["session"]:
                self._state["session"] = frame["session"]
                last_seq = -1
                self.audit(kind="session_resync", session=frame["session"],
                           seq=frame["seq"])
            elif last_rx > 0 and (now_ms - last_rx > SEQ_RESYNC_MS):
                last_seq = -1
                self.audit(kind="seq_resync", reason="idle_gap",
                           gap_ms=int(now_ms - last_rx), seq=frame["seq"])
            if frame["seq"] <= last_seq:
                if frame["seq"] <= 2 and last_seq > 2:
                    # 发送端重启（seq 回到 1）；session 相同也认，重同步后接受
                    last_seq = -1
                    self.audit(kind="seq_resync", reason="restart", seq=frame["seq"])
                else:
                    self._drop("reorder", seq=frame["seq"], last=last_seq)
                    return None
            self._state["seq"] = frame["seq"]
            self._state["last_rx"] = now_ms
            self._state["recv"] += 1
            keys = frame["keys"]
            self._state["keys"] = keys
            if keys["estop"]:
                if not self._estop_latched:
                    # 只在**进入锁存的第一次**重置锚定标志。若每帧都重置，
                    # 连续的 estop 帧会让 ref 反复追随实测 = 零阻尼，制动距离翻倍
                    # （实测 run_isaac_unity_v2c：6.75→7.25 s 重锚三次，0.0909 → 0.2728 m）。
                    self._estop_anchored = False
                self._estop_latched = True
                self._estop_until = now_ms + ESTOP_FREEZE_MS
                self.audit(kind="estop_latched", seq=frame["seq"])
            elif self._estop_latched:
                self._maybe_clear_latch(now_ms, keys, frame["seq"])
            return frame

    def _maybe_clear_latch(self, now_ms, keys, seq):
        """冻结结束后才谈得上解除；按住运动键一律不复走（protocol_v2 §6）。"""
        if now_ms < self._estop_until:
            return
        motion = any(keys.get(k) for k in MOTION_KEYS)
        if not motion and not keys.get("deadman", False):
            self._estop_latched = False
            self._estop_anchored = False
            self.audit(kind="estop_cleared_release", seq=seq)
        elif keys.get("arm") and not motion:
            self._estop_latched = False
            self._estop_anchored = False
            self.audit(kind="estop_cleared_rearm", seq=seq)
        elif motion:
            self.audit(kind="estop_held_blocked", seq=seq)

    # ---------------- UDP 线程 ----------------
    def start(self):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 20)
        except OSError:
            pass
        self.sock.bind((self.host, self.port))
        self.sock.settimeout(0.2)
        self._thr = threading.Thread(target=self._rx_loop, daemon=True)
        self._thr.start()
        self.audit(kind="bind", port=self.port, host=self.host, v=PROTO_V)
        return self

    def _rx_loop(self):
        while not self._stop.is_set():
            try:
                # 65535 缓冲：UDP 最大载荷 65507，永远不会 WSAEMSGSIZE
                data, _ = self.sock.recvfrom(RECV_BUF)
            except socket.timeout:
                continue
            except OSError:
                if self._stop.is_set():
                    break
                # 任何 socket 错误都不退线程（v1 的 P0-1）
                self.audit(kind="rx_error", err="socket OSError")
                time.sleep(0.01)
                continue
            try:
                self.ingest(data)
            except Exception as exc:                     # noqa: BLE001
                self.audit(kind="rx_error", err=type(exc).__name__)

    def close(self):
        self._stop.set()
        if self._thr:
            self._thr.join(timeout=1.0)
        try:
            if self.sock:
                self.sock.close()
        except OSError:
            pass
        if self._logf:
            self._logf.close()
            self._logf = None
        if self._tracef:
            self._tracef.close()
            self._tracef = None

    # ---------------- 每帧：意图 -> setpoint ----------------
    def anchor(self, measured):
        """首次拿到实测位姿时锚定起点。"""
        if self._base is None and measured is not None:
            self._base = [float(measured[0]), float(measured[1]), float(measured[2])]
        return self._base

    def step(self, dt=DT, measured=None):
        """dt 必须是调用方实测步长（Isaac 物理 DT=1/60），不得写死 1/30。"""
        if not (dt and dt > 0.0):
            dt = DT
        now = time.monotonic() * 1000.0
        with self._lock:
            keys = dict(self._state["keys"])
            last_rx = self._state["last_rx"]
            latched = self._estop_latched
            until = self._estop_until
        self.anchor(measured)
        stale = (last_rx <= 0.0) or (now - last_rx > STALE_MS)
        frozen = latched and (now < until)
        blocked = frozen or latched or stale or (not keys.get("deadman", False))

        if blocked:
            tx = ty = tz = tyaw = 0.0
        else:
            sx = (1.0 if keys["w"] else 0.0) - (1.0 if keys["s"] else 0.0)
            sy = (1.0 if keys["a"] else 0.0) - (1.0 if keys["d"] else 0.0)
            sz = (1.0 if keys["up"] else 0.0) - (1.0 if keys["down"] else 0.0)
            syaw = (1.0 if keys["q"] else 0.0) - (1.0 if keys["e"] else 0.0)
            n = max(1.0, (sx * sx + sy * sy) ** 0.5)      # 对角归一化
            bx, by = sx / n * V_XY_MAX, sy / n * V_XY_MAX
            h = self._heading * _DEG
            tx = bx * _cos(h) - by * _sin(h)
            ty = bx * _sin(h) + by * _cos(h)
            tz = sz * V_Z_MAX
            tyaw = syaw * YAW_MAX

        def ramp(cur, tgt, amax):
            lim = amax * dt
            d = tgt - cur
            return cur + max(-lim, min(lim, d))

        sp = self._sp
        sp["vx"] = ramp(sp["vx"], tx, A_XY_MAX)
        sp["vy"] = ramp(sp["vy"], ty, A_XY_MAX)
        sp["vz"] = ramp(sp["vz"], tz, A_Z_MAX)
        sp["yaw_rate"] = ramp(sp["yaw_rate"], tyaw, A_YAW_MAX)
        self._heading += sp["yaw_rate"] * dt
        self._heading = max(-180.0, min(180.0, self._heading))

        # 范围限幅：按**实测位姿**判（v2；v1 用开环自积分会漂）
        clamped = []
        if self._base is not None and measured is not None:
            actual = [float(measured[0]) - self._base[0],
                      float(measured[1]) - self._base[1],
                      float(measured[2]) - self._base[2]]
            for axis, key, lim in ((0, "vx", RANGE_XY), (1, "vy", RANGE_XY), (2, "vz", RANGE_Z)):
                if abs(actual[axis]) >= lim and (actual[axis] > 0) == (sp[key] > 0):
                    sp[key] = 0.0
                    clamped.append(key + "_range")
        off = self._off
        for axis, key in ((0, "vx"), (1, "vy"), (2, "vz")):
            off[axis] += sp[key] * dt
        for axis, lim in ((0, RANGE_XY), (1, RANGE_XY), (2, RANGE_Z)):
            if abs(off[axis]) > lim:
                off[axis] = max(-lim, min(lim, off[axis]))
                sp[("vx", "vy", "vz")[axis]] = 0.0
                clamped.append(("x", "y", "z")[axis] + "_off")
        if clamped:
            self._state["clamps"] += 1
            self.audit(kind="clamp", axes=clamped)
        # v2 急停语义：进入锁存时把参考**一次性**锚定到当时的实测位姿，之后冻结。
        #   - 逐帧跟随实测 = 零阻尼，实测滑行 1.11 m（run_isaac_unity_v2）；
        #   - 沿用旧 ref   = 机体朝旧目标继续加速，实测 0.49 m（run_isaac_v2b）；
        #   - 一次性锚定：机体越往前漂，位置误差越负，控制器反向刹车。
        if (latched and not self._estop_anchored
                and measured is not None and self._base is not None):
            for i in (0, 1, 2):
                self._off[i] = float(measured[i]) - self._base[i]
            self._estop_anchored = True
        if frozen:
            self.audit(kind="estop_freeze")
        if stale:
            self.audit(kind="stale_hover")

        base = self._base if self._base is not None else [0.0, 0.0, 0.0]
        ref = [base[0] + off[0], base[1] + off[1], base[2] + off[2]]
        meas = ([float(measured[0]), float(measured[1]), float(measured[2])]
                if measured is not None else None)
        meta = {"stale": stale, "frozen": frozen, "freeze": frozen,
                "latched": latched, "blocked": blocked, "seq": self._state["seq"],
                "heading": self._heading,
                "yaw_mode": "heading_rotating_frame", "attitude_yaw_applied": False}
        if self._tracef:
            self._tracef.write(json.dumps(
                {"t": round(now, 3), "ref": [round(v, 6) for v in ref],
                 "meas": [round(v, 6) for v in meas] if meas else None,
                 "sp": {k: round(v, 6) for k, v in sp.items()},
                 "stale": stale, "frozen": frozen, "latched": latched,
                 "seq": self._state["seq"], "heading": round(self._heading, 4)},
                ensure_ascii=False) + "\n")
        return dict(sp), ref, meta

    def label(self, measured=None):
        mode = "ESTOP" if self._estop_latched else "HMI"
        if measured is not None and self._base is not None:
            return ("%s | off=(%.2f,%.2f,%.2f) hdg=%.0f | seq=%d drops=%s"
                    % (mode, self._off[0], self._off[1], self._off[2],
                       self._heading, self._state["seq"], self.drops or "{}"))
        return "%s | seq=%d" % (mode, self._state["seq"])

    def summary(self):
        return {"recv": self._state["recv"], "drops": dict(self.drops),
                "clamps": self.clamps, "session": self._state["session"],
                "seq": self._state["seq"], "estop_latched": self._estop_latched}


# ---------------- 小三角函数（不引 numpy，便于静态审计与独立测试）----------------
def _sin(x):
    import math
    return math.sin(x)


def _cos(x):
    import math
    return math.cos(x)


# ---------------- Isaac 侧接线：只写 flight.ref[:] ----------------
_global = {"rx": None}


def attach(log_path=None, port=PORT, host=HOST, trace_path=None):
    """由 teleop_m1 在 --r3-hmi 时调用。返回 HmiReceiver（已 bind）。"""
    rx = HmiReceiver(port=port, log_path=log_path, host=host,
                     trace_path=trace_path).start()
    _global["rx"] = rx
    return rx


def get():
    return _global["rx"]


def apply_to_flight(flight, measured=None, dt=DT, rx=None):
    """把意图积分成位置 setpoint 并写进 flight.ref（唯一写操作）。

    不碰 flight 的其它属性、不碰任何判据代码路径（protocol_v2 §9 / J6）。
    """
    rx = rx or _global["rx"]
    if rx is None:
        return None
    sp, ref, meta = rx.step(dt, measured)
    flight.ref[:] = ref
    return sp, ref, meta


# ---------------- 独立自测 ----------------
def selftest(secs, log_path, trace_path=None):
    rx = HmiReceiver(log_path=log_path, trace_path=trace_path).start()
    t0 = time.monotonic()
    prev = t0
    marks = {}
    while time.monotonic() - t0 < secs:
        now = time.monotonic()
        dt = now - prev
        prev = now
        sp, ref, meta = rx.step(dt)
        el = now - t0
        if meta["frozen"] and "freeze" not in marks:
            marks["freeze"] = (round(el, 3), dict(sp))
        if meta["stale"] and "stale" not in marks and el > 0.5:
            marks["stale"] = (round(el, 3), dict(sp))
        time.sleep(DT)
    print("[selftest] marks=%s" % json.dumps(marks, ensure_ascii=False), flush=True)
    print("[selftest] summary=%s" % json.dumps(rx.summary(), ensure_ascii=False), flush=True)
    rx.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--selftest", action="store_true")
    ap.add_argument("--secs", type=float, default=12.0)
    ap.add_argument("--log", default=None)
    ap.add_argument("--trace", default=None)
    ap.add_argument("--port", type=int, default=PORT)
    ap.add_argument("--host", default=HOST)
    a = ap.parse_args()
    if a.selftest:
        selftest(a.secs, a.log, a.trace)
    else:
        print("bind %s:%d ... (Ctrl+C 退出)" % (a.host, a.port))
        rx = attach(a.log, a.port, a.host, a.trace)
        try:
            while True:
                sp, ref, meta = rx.step()
                print("[hmi] %s ref=%s sp=%s"
                      % (rx.label(), [round(v, 3) for v in ref], sp), flush=True)
                time.sleep(DT)
        except KeyboardInterrupt:
            rx.close()


if __name__ == "__main__":
    main()
