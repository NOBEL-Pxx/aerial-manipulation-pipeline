import json, pathlib
p = pathlib.Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\stop_direction_20261120\summary.json")
s = json.loads(p.read_text(encoding="utf-8"))["summary"]
print("by_verdict", json.dumps(s["by_verdict"]))
for eps in ("zero", "terminal", "dynamic"):
    print(eps, {k: (v["min_slack"], v["violating"], v["endpoint_vs_station"])
                for k, v in s["readings"][eps].items()})
