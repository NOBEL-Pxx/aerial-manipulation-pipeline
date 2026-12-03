import pathlib

p = pathlib.Path(r"C:\Users\Administrator\AppData\Local\Temp\supp_20261120\README.md")
t = p.read_text(encoding="utf-8")

pairs = [
    ("After extraction on 2026-11-20, the three audits were re-run here with the packaged runs:",
     "After extraction on 2026-11-20, the audits below were re-run here with the packaged runs:"),
    ("python code/audit_tracking_tube.py           # VI tracking tube, 74 runs (~1 min)",
     "python code/audit_tracking_tube.py           # VI tracking tube, the 14 run logs shipped here (~1 min)"),
    ("* `audit_tracking_tube.py` → `runs 74, included 73, cruise_frames 215,089, cross max 0.2084 m,\n"
     "  median 0.1338 m, lag median 0.475 m` — identical to `summary.json`.",
     "* `audit_tracking_tube.py` → the script walks every `global_frames.jsonl` it finds, so inside this\n"
     "  package it replays the 14 run logs the package carries: `runs 14, included 14, cruise_frames\n"
     "  40,679, cross max 0.2084 m, lag 1.381 m`. The maximum, which is the quantity the paper charges,\n"
     "  is reproduced; `summary.json` covers all 74 runs of the full results tree (215,089 frames,\n"
     "  median 0.1338 m) because the other 60 logs stay on the machine that flew them and only their\n"
     "  per-run decomposition is shipped, as `runs/*.csv`."),
]
for old, new in pairs:
    assert t.count(old) == 1, old[:60]
    t = t.replace(old, new)
p.write_text(t, encoding="utf-8")
print("ok", len(t))
