import json, pathlib
base = pathlib.Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\stop_margin_audit_20261119")
score = json.loads((base / "score.json").read_text(encoding="utf-8"))
for row in score:
    print(row)
print()
print(json.loads((base / "PREREG.json").read_text(encoding="utf-8")))
