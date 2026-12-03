import io
import re

P = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.tex"
src = io.open(P, encoding="utf-8").read()

lines = src.split("\n")
VS = ("clear", "blocked", "undecidable")

print("=== bare verdict words not wrapped in \\textsc{} ===")
for i, ln in enumerate(lines, 1):
    # remove textsc spans first
    stripped = re.sub(r"\\textsc\{(clear|blocked|undecidable)\}", "XX", ln)
    for w in VS:
        for m in re.finditer(r"\b" + w + r"\b", stripped, flags=re.I):
            print(f"L{i}: ...{stripped[max(0,m.start()-45):m.end()+35]}...")

print()
print("=== criterion / criteria usage ===")
for i, ln in enumerate(lines, 1):
    for m in re.finditer(r"\bcriteri(on|a)\b", ln, flags=re.I):
        frag = ln[max(0, m.start() - 40):m.end() + 30]
        print(f"L{i} [{m.group(0)}]: ...{frag}...")

print()
print("=== 'clearance' vs 'gap' counts ===")
print("clearance:", len(re.findall(r"clearance", src, flags=re.I)))
print("gap:", len(re.findall(r"\bgap\b", src, flags=re.I)))

print()
print("=== 'criterion' adjectivial forms for the three ===")
for pat in [r"perception\s+voxel", r"static[-\\ ]asset", r"contact\s+report",
            r"occupancy\s+map", r"occupancy\s+memory", r"voxel\s+map"]:
    print(f"{pat}: {len(re.findall(pat, src, flags=re.I))}")
