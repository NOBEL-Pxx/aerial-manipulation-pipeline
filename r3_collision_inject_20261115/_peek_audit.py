import json, pathlib
d = pathlib.Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\supercover_audit_20261120_v2")
rep = json.loads((d/"report.json").read_text(encoding="utf-8"))
print("report type", type(rep), len(rep))
print(json.dumps(rep[0], ensure_ascii=False)[:1200])
print("----")
q = json.loads((d/"guarded_fallback_gui_v2_20261119_visible_guarded.json").read_text(encoding="utf-8"))
print("run type", type(q), len(q) if not isinstance(q, dict) else list(q.keys()))
if isinstance(q, dict):
    for k, v in q.items():
        print(" ", k, type(v).__name__, (len(v) if hasattr(v, "__len__") else v))
    for k in q:
        if isinstance(q[k], list) and q[k]:
            print("first of", k, json.dumps(q[k][0], ensure_ascii=False)[:600])
            break
else:
    print(json.dumps(q[0], ensure_ascii=False)[:1200])
