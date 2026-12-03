import json
from pathlib import Path

D = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\collision_S2_static")
for name in ("campus_clearance.json", "campus_mesh_clearance.json", "summary.json"):
    p = D / name
    d = json.loads(p.read_text(encoding="utf-8"))
    print("=" * 60)
    print(name, "->", type(d).__name__)
    if isinstance(d, dict):
        for k, v in d.items():
            if isinstance(v, list):
                print(f"  {k}: list len={len(v)}  head={v[:3]}")
            elif isinstance(v, dict):
                print(f"  {k}: dict keys={list(v)[:12]}")
            else:
                print(f"  {k}: {v}")
