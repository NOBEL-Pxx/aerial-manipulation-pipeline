import pathlib, sys
R = pathlib.Path(r'C:\Users\Administrator\AppData\Local\Temp\supp_20261120\README.md')
t = R.read_text(encoding='utf-8')
old = ("* `audit_tracking_tube.py` → the script walks every `global_frames.jsonl` it finds, so inside this\n"
       "  package it replays the 14 run logs the package carries: `runs 14, included 14, cruise_frames\n"
       "  40,679, cross max 0.2084 m, lag 1.381 m`. The maximum, which is the quantity the paper charges,\n"
       "  is reproduced; `summary.json` covers all 74 runs of the full results tree (215,089 frames,\n"
       "  median 0.1338 m) because the other 60 logs stay on the machine that flew them and only their\n"
       "  per-run decomposition is shipped, as `runs/*.csv`.")
new = ("* `audit_tracking_tube.py` → the script walks every `global_frames.jsonl` it finds, so inside this\n"
       "  package it replays the 14 run logs the package carries: `runs 14, cruise_frames 40,679,\n"
       "  cross max 0.2084 m, median 0.1352 m, same-frame max 1.1868 m, ahead max -0.0522 m, behind\n"
       "  2.3406 m, beyond end -0.4407 m`. The maximum, which is the quantity that separated the two\n"
       "  objects in round 23, and the maximum lag are reproduced; the median and the progress figures\n"
       "  move by a few millimetres to a few centimetres because the 74-run tree (215,089 frames,\n"
       "  median 0.1338, same-frame max 1.1872, ahead -0.0446, beyond -0.2877) is not shipped whole ---\n"
       "  the other 60 logs stay on the machine that flew them and only their per-run decomposition\n"
       "  travels with the package, as `runs/*.csv`.")
if t.count(old) != 1:
    sys.exit("count %d" % t.count(old))
t = t.replace(old, new)
R.write_text(t, encoding='utf-8')
print("readme patched", len(t))
