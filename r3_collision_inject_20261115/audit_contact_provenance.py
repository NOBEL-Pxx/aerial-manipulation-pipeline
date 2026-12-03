"""Read frozen contact traces and manuscript revisions without altering them."""

import hashlib
import json
from datetime import datetime, timezone
from pathlib import Path


PAPER = Path(__file__).resolve().parent
ROOT = PAPER.parent
RUNS = [
    "sweep_d_rep",
    "sweep_m8_local_sticky_deg",
    "sweep_m8_leg_tick_deg",
    "sweep_m8_leg_sticky_deg",
]


def file_record(path):
    data = path.read_bytes()
    return {
        "path": str(path),
        "bytes": len(data),
        "sha256": hashlib.sha256(data).hexdigest(),
        "mtime_utc": datetime.fromtimestamp(
            path.stat().st_mtime, timezone.utc
        ).isoformat(),
    }


def inspect_run(name):
    directory = ROOT / name
    probe_path = directory / "contact_probe.json"
    probe = json.loads(probe_path.read_text(encoding="utf-8"))
    summary = json.loads((directory / "summary.json").read_text(encoding="utf-8"))
    events = probe["events"]
    frames = sorted({event["frame"] for event in events})
    return {
        "run": name,
        "files": [file_record(directory / filename) for filename in
                  ("contact_probe.json", "summary.json", "flight.npy")],
        "result": summary.get("result"),
        "passed": summary.get("passed"),
        "minimum_center_clearance_m": summary.get("obstacle_min_center_clearance_m"),
        "sensors": probe.get("sensors"),
        "sensor_ok": probe.get("sensor_ok"),
        "errors": probe.get("errors"),
        "polled_frames": probe.get("polled_frames"),
        "reported_contact_events": probe.get("contact_events"),
        "stored_records": len(events),
        "distinct_stored_contact_frames": len(frames),
        "record_cap_reached": len(events) == 200,
        "total_contact_records_lower_bound": len(events),
        "first_stored_event": events[0] if events else None,
        "last_stored_event": events[-1] if events else None,
        "maximum_force_L1_N": probe.get("max_net_force_N"),
        "stored_event_sensors": sorted({event["sensor"] for event in events}),
        "positions_are": "vehicle positions, not contact points",
        "contact_points_and_normals_recorded": False,
        "total_duration_recoverable": False,
    }


def manuscript_record(path):
    source = path.read_text(encoding="utf-8")
    return {
        **file_record(path),
        "disable_rows": [line.strip() for line in source.splitlines()
                         if " & disable & " in line],
    }


def main():
    probe_source = (ROOT / "collision_probe.py").read_text(encoding="utf-8")
    if "if len(self.events) < 200:" not in probe_source:
        raise RuntimeError("Recording cap changed. Review audit interpretation.")
    if "flat.abs().sum(dim=1)" not in probe_source:
        raise RuntimeError("Force metric changed. Review audit interpretation.")
    revisions = [
        PAPER / "main.tex.bak_round10_20261119_163047",
        PAPER / "main.tex",
    ]
    report = {
        "schema": "contact_provenance_v1",
        "generated_utc": datetime.now(timezone.utc).isoformat(),
        "probe_source": file_record(ROOT / "collision_probe.py"),
        "runs": [inspect_run(name) for name in RUNS],
        "manuscripts": [manuscript_record(path) for path in revisions],
        "interpretation": {
            "collision_in_all_four_runs": True,
            "exactly_200_physical_contacts_proven": False,
            "historical_sensor_configuration_proven_by_current_source": False,
            "mtime_is_immutable_provenance": False,
            "new_simulation_performed_by_this_audit": False,
            "original_zero_reading_script_identified": False,
        },
    }
    output = PAPER / "contact_provenance_2026-11-19.json"
    output.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n",
                      encoding="utf-8")
    for row in report["runs"]:
        print(f"{row['run']}: saved={row['stored_records']} cap_reached="
              f"{row['record_cap_reached']} peak_L1={row['maximum_force_L1_N']} N")
    print(output)


if __name__ == "__main__":
    main()
