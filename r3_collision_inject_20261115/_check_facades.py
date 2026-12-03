import json
from pathlib import Path

R = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划")

print("=== rotation (a_yaw) ===")
for tag in ("a_yaw15", "a_yaw30", "a_yaw45", "a_yaw60"):
    s = json.loads((R / f"sweep_{tag}" / "summary.json").read_text(encoding="utf-8"))
    c = json.loads((R / f"sweep_{tag}" / "contact_probe.json").read_text(encoding="utf-8"))
    print(
        f"{tag}: clr={s['obstacle_min_center_clearance_m']!r} bldg={s['building_min_center_clearance_m']!r} "
        f"peak={c['max_net_force_N']!r} events={c['contact_events']!r}"
    )

print()
print("=== four facades (c_k) ===")
for i in range(4):
    s = json.loads((R / f"sweep_c_k{i}" / "summary.json").read_text(encoding="utf-8"))
    cp = R / f"sweep_c_k{i}" / "contact_probe.json"
    c = json.loads(cp.read_text(encoding="utf-8")) if cp.exists() else {}
    print(
        f"k{i}: clr={s['obstacle_min_center_clearance_m']!r} len={s['initial_prediction']['length_m']!r} "
        f"peak={c.get('max_net_force_N')!r} events={c.get('contact_events')!r}"
    )
