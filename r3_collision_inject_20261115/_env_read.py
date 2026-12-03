import json, pathlib
p = pathlib.Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\contract_envelope_20261120\summary.json")
s = json.loads(p.read_text(encoding="utf-8"))["summary"]
print("queries", s["queries"])
print(json.dumps(s["by_verdict"], indent=1))
print(json.dumps(s["failures"], indent=1))
