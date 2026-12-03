import io
import re

P = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.tex"
src = io.open(P, encoding="utf-8").read()
lines = src.split("\n")

TOK = [
    ("133.7", "peak contact force"),
    ("202", "consecutive contact frames"),
    ("200", "contact events"),
    ("3.37", "seconds of contact"),
    ("9.01", "geometry clearance"),
    ("0.2505", "recomputed clearance"),
    ("0.2502", "internal clearance"),
    ("0.0003", "the delta"),
    ("3.42", "perception-on clearance"),
    ("0.680", "predicted clearance"),
    ("0.449", "coverage"),
    ("28", "injection distance"),
    ("falsifi", "falsifiability"),
    ("design principle", "four principles"),
]

print("=== abstract claims -> body occurrences ===")
for tok, lab in TOK:
    hits = [i for i, ln in enumerate(lines, 1) if tok in ln]
    body = [h for h in hits if h != 32]
    flag = "OK " if body else "!! "
    print(f"{flag}{tok:>10} {lab:<26} lines={hits}")

print()
print("=== section / float labels and their refs ===")
labs = re.findall(r"\\label\{(.+?)\}", src)
print("labels:", labs)
for lb in labs:
    n = len(re.findall(r"\\ref\{" + re.escape(lb) + r"\}", src))
    print(f"  {lb:<16} refs={n}")
