import json, pathlib
for rel in ("braking_boundary_20261120", "braking_boundary_holdout_20261120"):
    p = pathlib.Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results") / rel / "score.json"
    d = json.loads(p.read_text(encoding="utf-8"))
    print("==", rel, type(d).__name__)
    if isinstance(d, dict):
        print("keys", list(d.keys()))
        for k, v in d.items():
            if isinstance(v, list) and v:
                print("list", k, len(v), "first:", json.dumps(v[0], ensure_ascii=False)[:400])
            elif isinstance(v, dict):
                print("dict", k, list(v.keys())[:8])
    else:
        print(len(d), json.dumps(d[0], ensure_ascii=False)[:500])
