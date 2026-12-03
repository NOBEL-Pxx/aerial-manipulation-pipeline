# -*- coding: utf-8 -*-
"""只读接触探针：逐步读取机体接触传感器的净接触力，记录任何非零接触。

设计约束
- 只读：只读 sensor.data.net_forces_w，不回写控制、不施加任何力
- 失败隔离：传感器缺失/读取异常只记 errors，绝不抛回巡检主循环
- 判据：净接触力 > 1e-6 N 即视为一次接触事件（阈值远低于任何物理接触量级）
"""
import json
from pathlib import Path


class ContactProbe:
    def __init__(self, scene, names, outdir):
        self.outdir = Path(outdir)
        self.names = list(names)
        self.sensors = []
        self.errors = []
        for n in self.names:
            try:
                self.sensors.append((n, scene[n]))
            except Exception as exc:                      # noqa: BLE001
                self.errors.append("init %s: %r" % (n, exc))
        self.polled = 0
        self.events = []
        self.max_force = 0.0
        self.max_force_l2 = 0.0
        self.total_records = 0
        self.contact_frames = 0
        self.first_contact_frame = None
        self.last_contact_frame = None

    def poll(self, frame=None, pos=None):
        self.polled += 1
        frame_contact = False
        for name, sensor in self.sensors:
            try:
                data = sensor.data.net_forces_w
                if data is None:
                    continue
                tensor = data.torch if hasattr(data, "torch") else data
                flat = tensor.reshape(-1, 3)
                mags = flat.abs().sum(dim=1)
                peak = float(mags.max().item()) if mags.numel() else 0.0
                l2 = float(flat.norm(dim=1).max().item()) if mags.numel() else 0.0
            except Exception as exc:                      # noqa: BLE001
                if len(self.errors) < 30:
                    self.errors.append("poll %s: %r" % (name, exc))
                continue
            if peak > 1e-6:
                frame_contact = True
                self.total_records += 1
                self.max_force = max(self.max_force, peak)
                self.max_force_l2 = max(self.max_force_l2, l2)
                if len(self.events) < 200:
                    self.events.append(dict(
                        sensor=name,
                        frame=int(frame) if frame is not None else None,
                        net_force_N=round(peak, 4), net_force_L2_N=round(l2, 4),
                        pos=[round(float(v), 3) for v in pos] if pos is not None else None))
        if frame_contact:
            self.contact_frames += 1
            if self.first_contact_frame is None:
                self.first_contact_frame = frame
            self.last_contact_frame = frame

    def summary(self):
        return dict(schema="contact_probe_v2", sensors=[n for n, _ in self.sensors],
                    sensor_ok=len(self.sensors), sensor_declared=len(self.names),
                    polled_frames=self.polled,
                    contact_events=len(self.events),
                    total_sensor_contact_records=self.total_records,
                    unique_contact_poll_frames=self.contact_frames,
                    contact_active_duration_s=self.contact_frames / 60.,
                    first_contact_frame=self.first_contact_frame,
                    last_contact_frame=self.last_contact_frame,
                    stored_records=len(self.events),
                    records_truncated=self.total_records > len(self.events),
                    force_metric="maximum per-body net force L1 norm",
                    position_semantics="vehicle root world position, not contact point",
                    max_net_force_L2_N=round(self.max_force_l2, 4),
                    max_net_force_N=round(self.max_force, 4),
                    errors=self.errors,
                    events=self.events)

    def write(self):
        out = self.outdir / "contact_probe.json"
        out.write_text(json.dumps(self.summary(), ensure_ascii=False, indent=2) + "\n",
                       encoding="utf-8")
        return out
