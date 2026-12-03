import json, pathlib
base = pathlib.Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\stop_margin_audit_20261119")
for name in ["baseline", "wait27", "wait33", "speed110"]:
    p = base / name / "summary.json"
    if not p.exists():
        print(name, "missing"); continue
    d = json.loads(p.read_text(encoding="utf-8"))
    print("==", name)
    for k, v in d.items():
        if isinstance(v, (int, float, str, bool)) or v is None:
            print("  ", k, "=", v)
        else:
            print("  ", k, "=", str(v)[:120])
print("== score.json")
print((base / "score.json").read_text(encoding="utf-8")[:1500])
