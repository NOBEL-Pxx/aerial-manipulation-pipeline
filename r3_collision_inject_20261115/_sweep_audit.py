import json
from pathlib import Path

BASE = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划")

hdr = f"{'run':22s} {'result':9s} {'pass':5s} {'clr(m)':>10s} {'bldg(m)':>11s} {'gate':>5s}"
print(hdr)
print("-" * len(hdr))

for d in sorted(BASE.glob("sweep_*")):
    s = d / "summary.json"
    if not s.exists():
        continue
    j = json.loads(s.read_text(encoding="utf-8"))
    clr = j.get("obstacle_min_center_clearance_m")
    bld = j.get("building_min_center_clearance_m")
    print(
        f"{d.name:22s} {str(j.get('result')):9s} {str(j.get('passed')):5s} "
        f"{(f'{clr:.4f}' if isinstance(clr, (int, float)) else '—'):>10s} "
        f"{(f'{bld:.4f}' if isinstance(bld, (int, float)) else '—'):>11s} "
        f"{str(j.get('gate_forced')):>5s}"
    )

# S2 本体
s2 = BASE / "r3_collision_inject_20261115" / "collision_S2_static" / "summary.json"
if not s2.exists():
    s2 = BASE / "collision_S2_static" / "summary.json"
if s2.exists():
    j = json.loads(s2.read_text(encoding="utf-8"))
    print(
        f"{'S2 (base)':22s} {str(j.get('result')):9s} {str(j.get('passed')):5s} "
        f"{j.get('obstacle_min_center_clearance_m'):.4f}".rjust(0)
    )
