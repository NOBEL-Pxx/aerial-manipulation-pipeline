import json
from pathlib import Path

BASE = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划")

print(f"{'run':17s} {'result':8s} {'clr':>8s} {'bldg':>9s} {'C/B/U':>10s} {'frc':>4s} {'ev':>5s} {'peak N':>8s}")
print("-" * 76)


def row(name, d):
    s = d / "summary.json"
    if not s.exists():
        return
    j = json.loads(s.read_text(encoding="utf-8"))
    gc = j.get("gate_counts") or {}
    clr = j.get("obstacle_min_center_clearance_m")
    bld = j.get("building_min_center_clearance_m")

    ev = peak = None
    cp = d / "contact_probe.json"
    if cp.exists():
        try:
            c = json.loads(cp.read_text(encoding="utf-8"))
            ev = c.get("contact_events")
            peak = c.get("max_net_force_N")
        except Exception:
            pass

    gcells = f"{gc.get('clear', 0)}/{gc.get('blocked', 0)}/{gc.get('undecidable', 0)}"
    print(
        f"{name:17s} {str(j.get('result')):8s} "
        f"{(f'{clr:.4f}' if isinstance(clr, float) else '—'):>8s} "
        f"{(f'{bld:.4f}' if isinstance(bld, float) else '—'):>9s} "
        f"{gcells:>10s} {str(j.get('gate_forced')):>4s} "
        f"{(str(ev) if ev is not None else '—'):>5s} "
        f"{(f'{peak:.1f}' if isinstance(peak, float) else '—'):>8s}"
    )


for d in sorted(BASE.glob("sweep_*")):
    row(d.name, d)

for p in (
    BASE / "r3_collision_inject_20261115" / "collision_S2_static",
    BASE / "collision_S2_static",
):
    if p.exists():
        row("S2(base)", p)
        break
