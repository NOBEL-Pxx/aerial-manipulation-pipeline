import json, pathlib
import numpy as np

p = pathlib.Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\tracking_tube_20261120\summary.json")
s = json.loads(p.read_text(encoding="utf-8"))
rows = []
for name, r in s["detail"].items():
    for ph in r["phases"]:
        if ph["phase"] == "Inspect route":
            rows.append((ph["inst_max"], ph["lag_max"], ph["cross_max"], name, ph["frames"]))
rows.sort(reverse=True)
print("inst_max  |lag|max  cross  run")
for r in rows[:12]:
    print(f"{r[0]:8.4f} {r[1]:8.4f} {r[2]:7.4f}  {r[3]}")

# sign behaviour in the worst runs: read the per-run csv
csvdir = p.parent / "runs"
for _, _, _, name, _ in rows[:4]:
    f = csvdir / (name.replace("/", "__") + ".csv")
    a = np.loadtxt(f, delimiter=",", skiprows=1)
    lag = a[:, -1]
    print(f"\n{name}: lag median {np.median(lag):+.3f} min {lag.min():+.3f} max {lag.max():+.3f} "
          f"std {lag.std():.3f} | cross median {np.median(a[:, -2]):.3f}")
