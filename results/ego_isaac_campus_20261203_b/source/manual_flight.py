# -*- coding: utf-8 -*-
"""manual_flight.py -- 无人机手动输入层（键盘/手柄 -> world 位置 setpoint -> FlightController）

协议：results/manual_flight_v1/protocol.md（2026-11-07，先于本文件落盘）。

设计约束：
1. 不改 teleop_m1.FlightController 本体。本模块只产出 3 维 world setpoint，
   由调用方写 flight.ref（位置级联入口；autonomous patrol 也走这条路径）。
2. 偏航：冻结控制器把 yaw 硬锁在 0（desired_quat=e2q(roll,pitch,0) 且
   tau_z=-KPY*(2.5*euler_z + wz)），本层照收 Q/E 与右摇杆 RX 并记录，
   但状态报 YAW_LOCKED，不假装生效。
3. 默认关闭：teleop_m1 只有 --manual-flight 才构造本对象；关闭时零开销零改动。
4. 纯 numpy，无 Isaac 依赖；`python manual_flight.py --selftest` 可脱机自检。
"""

from __future__ import annotations

import math

import numpy as np

DT_DEFAULT = 1.0 / 60.0
HOVER_Z_DEFAULT = 1.30

# 键名 -> 轴指令（世界系；yaw 锁定后机体系与 world 近似同向）
# 键名统一走 _canonical()：兼容 Kit 的 'KEY_UP' 与裸 'UP' 两种写法
KEY_AXES = {
    # 飞控只用方向键/翻页键：字母键全部交还 Kit 与输入法（F=Kit Frame，WASD 会被输入法吃掉）。
    'UP': (1.0, 0.0, 0.0), 'DOWN': (-1.0, 0.0, 0.0),
    'LEFT': (0.0, 1.0, 0.0), 'RIGHT': (0.0, -1.0, 0.0),
}
CONTROL_KEYS = {'LEFT_CONTROL', 'RIGHT_CONTROL', 'LEFT_CTRL', 'RIGHT_CTRL', 'CTRL', 'CONTROL'}
YAW_KEYS = {'Q': -1.0, 'E': 1.0}
STOP_KEYS = ('F8',)
# 面板提示：字母键全部交给 Kit/输入法，飞控只用方向键 + Home/End/PgUp/PgDn。
KEY_HINT = 'Arrows: move | Ctrl+Up/Down: altitude | F8: hold'


def _canonical(name: str) -> str:
    """'KeyboardInput.KEY_UP' / 'KEY_UP' / 'UP' -> 'UP'；'KEY_LEFT_BRACKET' -> 'LEFT_BRACKET'。"""
    token = str(name).split('.')[-1].strip().upper()
    if token.startswith('KEY_') and len(token) > 4:
        token = token[4:]
    return token

# XInput 结构（Windows 自带 xinput1_4.dll）
XINPUT_GAMEPAD_CONNECTED = 0
XINPUT_STICK_DEADZONE = 0.18
XINPUT_TRIGGER_DEADZONE = 30  # 0..255


class ManualFlightInput:
    """键盘/手柄 -> world 位置 setpoint；只产出指令，不接触控制器内部状态。"""

    def __init__(self, home_xy=(0.0, 0.0), z_home=HOVER_Z_DEFAULT, *,
                 max_speed=0.30, max_vspeed=0.25, xy_limit=0.80,
                 z_min=0.80, z_max=1.80, max_deviation=0.60):
        self.origin_xy = np.asarray(home_xy, dtype=np.float64).reshape(2)
        self.max_speed = float(max_speed)
        self.max_vspeed = float(max_vspeed)
        self.xy_limit = float(xy_limit)
        self.z_min = float(z_min)
        self.z_max = float(z_max)
        self._configured_z_range = (self.z_min, self.z_max)
        self._near_limits = (self.xy_limit, self._configured_z_range, self.max_speed, self.max_vspeed)
        self.profile = 'near'
        self.max_deviation = float(max_deviation)
        self.setpoint = np.array([self.origin_xy[0], self.origin_xy[1], float(z_home)], dtype=np.float64)
        self.held: set[str] = set()
        self.yaw_cmd = 0.0
        self.yaw_locked = True
        self.events: list[tuple[float, str, str]] = []
        self.frames = 0
        self.last_velocity = np.zeros(3)
        self.guard_events = 0

    # ---- 输入 ----
    def on_key(self, name: str, pressed: bool) -> str | None:
        """返回动作名（'stop_pending' / 'axis' / 'yaw'）或 None（非本层按键）。"""
        name = _canonical(name)
        if name in STOP_KEYS:
            if pressed:
                return 'stop_pending'
            return None
        if name in KEY_AXES or name in CONTROL_KEYS:
            if pressed:
                self.held.add(name)
            else:
                self.held.discard(name)
            return 'axis'
        if name in YAW_KEYS:
            if pressed:
                self.held.add(name)
            else:
                self.held.discard(name)
            return 'yaw'
        return None

    def on_pad(self, pad) -> None:
        """pad: iterable of (axis_name, value in [-1,1])；轴名 'x','y','z','yaw'。"""
        vx = vy = vz = 0.0
        for name, value in pad:
            value = float(np.clip(value, -1.0, 1.0))
            if name == 'x':
                vx += value
            elif name == 'y':
                vy += value
            elif name == 'z':
                vz += value
            elif name == 'yaw':
                self.yaw_cmd = value
        self._pad_axes = (vx, vy, vz)

    # ---- 指令合成 ----
    def sync(self, position) -> np.ndarray:
        """急停/启用：setpoint 同步到实测位置，清空积分指令。"""
        self.setpoint = self._clip(np.asarray(position, dtype=np.float64).reshape(3))
        self.held.clear()
        self._pad_axes = None
        self.last_velocity = np.zeros(3)
        self.yaw_cmd = 0.0
        return self.setpoint.copy()

    def reanchor(self, position) -> np.ndarray:
        """Start a local manual envelope at the autonomous handoff pose."""
        position = np.asarray(position, dtype=np.float64).reshape(3)
        self.origin_xy = position[:2].copy()
        self.z_min, self.z_max = self._configured_z_range
        if not self.z_min <= position[2] <= self.z_max:
            half_height = (self.z_max-self.z_min)/2
            self.z_min = max(0., position[2]-half_height)
            self.z_max = self.z_min+2*half_height
        return self.sync(position)

    def select_profile(self, profile, position) -> np.ndarray:
        """Switch the manual limits and anchor the command to the current pose."""
        if profile == 'near':
            self.xy_limit, self._configured_z_range, self.max_speed, self.max_vspeed = self._near_limits
        elif profile == 'campus':
            self.xy_limit, self._configured_z_range = 10., (2., 20.)
            self.max_speed, self.max_vspeed = 1., .6
        else:
            raise ValueError(f'Unknown manual profile: {profile}')
        self.profile = profile
        return self.reanchor(position)

    def update(self, dt: float, position=None) -> np.ndarray:
        """按 dt 积分指令速度，返回受限后的 setpoint。不写控制器，只返回。"""
        self.frames += 1
        dt = float(dt)
        vx, vy, vz = 0.0, 0.0, 0.0
        control = bool(self.held & CONTROL_KEYS)
        for name in self.held:
            ax = ((0., 0., 1. if name == 'UP' else -1.)
                  if control and name in ('UP', 'DOWN') else KEY_AXES.get(name))
            if ax:
                vx += ax[0]
                vy += ax[1]
                vz += ax[2]
        pad = getattr(self, '_pad_axes', None)
        if pad:
            vx += pad[0]
            vy += pad[1]
            vz += pad[2]
        horizontal = math.hypot(vx, vy)
        if horizontal > 1.0:
            vx /= horizontal
            vy /= horizontal
            horizontal = 1.0
        velocity = np.array([
            self.max_speed * vx,
            self.max_speed * vy,
            self.max_vspeed * max(-1.0, min(1.0, vz)),
        ])
        if not np.all(np.isfinite(velocity)):
            velocity = np.zeros(3)
        self.last_velocity = velocity
        self.yaw_cmd = sum(YAW_KEYS[k] for k in self.held if k in YAW_KEYS)
        candidate = self.setpoint + velocity * dt
        if position is not None and np.all(np.isfinite(np.asarray(position, dtype=np.float64))):
            deviation = float(np.linalg.norm(np.asarray(position, dtype=np.float64).reshape(3) - self.setpoint))
            if deviation > self.max_deviation:
                # 偏差超限：不推进 setpoint（防止指令把机体继续推离），记一次事件
                self.guard_events += 1
                if self.guard_events <= 5 or self.guard_events % 300 == 0:
                    self.events.append((self.frames * dt, 'deviation_guard', '%.3f m' % deviation))
                candidate = self.setpoint.copy()
        self.setpoint = self._clip(candidate)
        return self.setpoint.copy()

    def _clip(self, value: np.ndarray) -> np.ndarray:
        clipped = np.array(value, dtype=np.float64)
        dx = float(np.clip(clipped[0] - self.origin_xy[0], -self.xy_limit, self.xy_limit))
        dy = float(np.clip(clipped[1] - self.origin_xy[1], -self.xy_limit, self.xy_limit))
        clipped[0] = self.origin_xy[0] + dx
        clipped[1] = self.origin_xy[1] + dy
        clipped[2] = float(np.clip(clipped[2], self.z_min, self.z_max))
        return clipped

    def status(self) -> dict:
        return {
            'setpoint': self.setpoint.copy(),
            'velocity': self.last_velocity.copy(),
            'keys': sorted(self.held),
            'yaw_cmd': float(self.yaw_cmd),
            'yaw_locked': bool(self.yaw_locked),
            'guard_events': int(self.guard_events),
        }

    def label(self, position=None) -> str:
        sp = self.setpoint
        text = 'MANUAL %s | sp=(%.2f,%.2f,%.2f)' % (self.profile.upper(), sp[0], sp[1], sp[2])
        if position is not None:
            position = np.asarray(position, dtype=np.float64).reshape(3)
            text += ' | err=%.3fm' % float(np.linalg.norm(position - sp))
        text += ' | keys=%s' % (','.join(k.replace('KEY_', '') for k in sorted(self.held)) or '-')
        text += ' | YAW_LOCKED'
        text += ' | ' + KEY_HINT
        return text


class XInputPad:
    """Windows XInput 手柄（ctypes 直读，无第三方依赖）。不可用时 poll() 返回 None。"""

    def __init__(self) -> None:
        import ctypes
        self.ctypes = ctypes

        class Gamepad(ctypes.Structure):
            _fields_ = [
                ('wButtons', ctypes.c_ushort),
                ('bLeftTrigger', ctypes.c_ubyte),
                ('bRightTrigger', ctypes.c_ubyte),
                ('sThumbLX', ctypes.c_short),
                ('sThumbLY', ctypes.c_short),
                ('sThumbRX', ctypes.c_short),
                ('sThumbRY', ctypes.c_short),
            ]

        class State(ctypes.Structure):
            _fields_ = [('dwPacketNumber', ctypes.c_ulong), ('gamepad', Gamepad)]

        self._State = State
        self._state = State()
        self.dll = None
        for name in ('xinput1_4', 'xinput9_1_0', 'xinput1_3'):
            try:
                self.dll = ctypes.WinDLL(name)
                break
            except OSError:
                self.dll = None
        self.connected = self._probe() if self.dll is not None else False

    def _probe(self) -> bool:
        for index in range(4):
            if self.dll.XInputGetState(index, self.ctypes.byref(self._state)) == 0:
                self.index = index
                return True
        self.index = None
        return False

    @staticmethod
    def _dead(value: int, deadzone: float) -> float:
        v = value / 32767.0
        return 0.0 if abs(v) < deadzone else v

    def poll(self):
        if not self.connected:
            return None
        if self.dll.XInputGetState(self.index, self.ctypes.byref(self._state)) != 0:
            return None
        g = self._state.gamepad
        axes = []
        lx = self._dead(g.sThumbLX, XINPUT_STICK_DEADZONE)
        ly = self._dead(g.sThumbLY, XINPUT_STICK_DEADZONE)
        rx = self._dead(g.sThumbRX, XINPUT_STICK_DEADZONE)
        rt = max(0, g.bRightTrigger - XINPUT_TRIGGER_DEADZONE) / 225.0
        lt = max(0, g.bLeftTrigger - XINPUT_TRIGGER_DEADZONE) / 225.0
        if abs(ly) > 0:
            axes.append(('x', ly))
        if abs(lx) > 0:
            axes.append(('y', -lx))
        if abs(rx) > 0:
            axes.append(('yaw', rx))
        if rt > 0:
            axes.append(('z', rt))
        if lt > 0:
            axes.append(('z', -lt))
        return axes


def selftest() -> int:
    """脱机自检：键位、归一化、限幅、急停、yaw 锁定旗标。"""
    failures = []

    def check(name, cond, detail=''):
        print(('PASS ' if cond else 'FAIL ') + name + ((' | ' + detail) if detail else ''))
        if not cond:
            failures.append(name)

    m = ManualFlightInput(max_speed=0.3, max_vspeed=0.25, xy_limit=0.8, z_min=0.8, z_max=1.8)
    m.sync([0.0, 0.0, 1.3])
    m.on_key('KEY_UP', True)
    for _ in range(60):
        sp = m.update(DT_DEFAULT)
    check('↑ 前移 1s≈0.30m', abs(sp[0] - 0.0 - 0.3) < 0.01, 'x=%.4f' % sp[0])
    check('速度上限', np.all(np.abs(m.last_velocity[:2]) <= 0.3 + 1e-9), str(np.round(m.last_velocity, 4)))
    m.on_key('KEY_UP', False)

    m.sync([0.0, 0.0, 1.3])
    m.on_key('KEY_UP', True)
    m.on_key('KEY_RIGHT', True)
    for _ in range(30):
        m.update(DT_DEFAULT)
    check('斜向归一化', abs(float(np.linalg.norm(m.last_velocity[:2])) - 0.3) < 1e-6,
          '|vh|=%.6f' % float(np.linalg.norm(m.last_velocity[:2])))
    m.on_key('KEY_UP', False)
    m.on_key('KEY_RIGHT', False)

    m.sync([0.0, 0.0, 1.3])
    m.on_key('KEY_UP', True)
    for _ in range(600):
        sp = m.update(DT_DEFAULT)
    check('水平限幅 +0.80m', abs(sp[0] - 0.8) < 1e-9, 'x=%.6f' % sp[0])
    m.on_key('KEY_UP', False)

    m.sync([0.0, 0.0, 1.3])
    m.on_key('LEFT_CONTROL', True)
    m.on_key('KEY_UP', True)
    for _ in range(600):
        sp = m.update(DT_DEFAULT)
    check('Ctrl+Up altitude limit', abs(sp[2] - 1.8) < 1e-9, 'z=%.6f' % sp[2])
    m.on_key('KEY_UP', False)

    m.sync([0.0, 0.0, 1.3])
    m.on_key('LEFT_CONTROL', True)
    m.on_key('KEY_DOWN', True)
    for _ in range(600):
        sp = m.update(DT_DEFAULT)
    check('Ctrl+Down altitude limit', abs(sp[2] - 0.8) < 1e-9, 'z=%.6f' % sp[2])
    m.on_key('KEY_DOWN', False)
    m.on_key('LEFT_CONTROL', False)

    # 预注册自检项：R/F 与 Kit 视口快捷键冲突，必须保持「不映射」。
    check('R/F 不再映射（交给 Kit）',
          m.on_key('KEY_R', True) is None and m.on_key('KEY_F', True) is None,
          'R/F released')

    # 预注册自检项：字母键全部退出飞控（WASD 也不映射），只留方向键/翻页键。
    check('WASD 不再映射（交还 Kit/输入法）',
          all(m.on_key(k, True) is None for k in ('KEY_W', 'KEY_A', 'KEY_S', 'KEY_D')),
          'WASD released')

    m.sync([0.0, 0.0, 1.3])
    m.on_key('RIGHT_CONTROL', True)
    m.on_key('KEY_UP', True)
    sp = m.update(DT_DEFAULT)
    check('Ctrl+Up ascends without forward motion', sp[2] > 1.3 and sp[0] == 0., 'z=%.4f' % sp[2])
    m.on_key('KEY_UP', False)
    m.sync([0.0, 0.0, 1.3])
    m.on_key('RIGHT_CONTROL', True)
    m.on_key('KEY_DOWN', True)
    sp = m.update(DT_DEFAULT)
    check('Ctrl+Down descends without backward motion', sp[2] < 1.3 and sp[0] == 0., 'z=%.4f' % sp[2])
    m.on_key('KEY_DOWN', False)
    m.on_key('RIGHT_CONTROL', False)
    check('Page keys do not command altitude',
          all(m.on_key(key, True) is None for key in ('PAGE_UP', 'PAGE_DOWN', 'HOME', 'END')))

    m.on_key('KEY_UP', True)
    m.update(DT_DEFAULT)
    m.sync([0.12, -0.03, 1.28])
    check('Hold synchronizes measured position', np.allclose(m.setpoint, [0.12, -0.03, 1.28]) and not m.held,
          str(np.round(m.setpoint, 3)))
    check('急停后速度归零', np.allclose(m.last_velocity, [0, 0, 0]), str(m.last_velocity))

    m.on_key('KEY_Q', True)
    m.update(DT_DEFAULT)
    st = m.status()
    check('yaw 指令被接收', abs(st['yaw_cmd'] + 1.0) < 1e-9, 'yaw_cmd=%.2f' % st['yaw_cmd'])
    check('yaw 锁定旗标', st['yaw_locked'] is True)
    m.on_key('KEY_Q', False)

    m.on_key('KEY_UP', True)
    m.update(DT_DEFAULT, position=np.array([3.0, 0.0, 1.3]))
    check('偏差保护不推进', m.guard_events >= 1, 'guard=%d' % m.guard_events)
    m.on_key('KEY_UP', False)

    m.on_key('KEY_LEFT', True)
    m.on_key('KEY_LEFT', False)
    m.update(DT_DEFAULT)
    check('松键后为零指令', np.allclose(m.last_velocity, [0, 0, 0]), str(m.last_velocity))

    check('裸键名兼容', m.on_key('up', True) == 'axis' and m.on_key('Key_Up', False) == 'axis')
    check('Space passes through; F8 requests hold', m.on_key('LEFT_BRACKET', True) is None
          and m.on_key('KEY_SPACE', True) is None and m.on_key('KEY_F8', True) == 'stop_pending')

    pad = XInputPad()
    print('INFO XInput 手柄连接=%s（无设备时键盘照常可用）' % pad.connected)

    print('RESULT %s (%d failed)' % ('PASSED' if not failures else 'FAILED', len(failures)))
    return 0 if not failures else 1


if __name__ == '__main__':
    import sys
    sys.exit(selftest())
