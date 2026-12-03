import json
from pathlib import Path

R = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划")
p = R / "sweep_a_yaw30" / "contact_probe.json"
d = json.loads(p.read_text(encoding="utf-8"))
print("top-level keys:", list(d) if isinstance(d, dict) else type(d).__name__)
if isinstance(d, dict):
    for k, v in d.items():
        if isinstance(v, list):
            print(f"  {k}: list len={len(v)}")
            if v and isinstance(v[0], dict):
                print(f"    first item keys: {list(v[0])}")
        elif isinstance(v, dict):
            print(f"  {k}: dict keys={list(v)[:12]}")
        else:
            print(f"  {k}: {v}")
