import json, pathlib
p = pathlib.Path(r"C:\Users\Administrator\AppData\Local\Temp\supp_20261120\results\tracking_tube_20261120\summary.json")
s = json.loads(p.read_text(encoding="utf-8"))
print({k: v for k, v in s.items() if not isinstance(v, (list, dict))})
print("csv", len(list((p.parent / "runs").glob("*.csv"))))
r = pathlib.Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\tracking_tube_20261120\summary.json")
print("root", {k: v for k, v in json.loads(r.read_text(encoding="utf-8")).items() if not isinstance(v, (list, dict))})
