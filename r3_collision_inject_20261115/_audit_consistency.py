import io
import re
import sys

P = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.tex"
lines = io.open(P, encoding="utf-8").read().splitlines()

labels = {}
refs = {}
cites = []
bibitems = []

for i, ln in enumerate(lines, 1):
    for m in re.finditer(r"\\label\{([^}]*)\}", ln):
        labels.setdefault(m.group(1), []).append(i)
    for m in re.finditer(r"\\ref\{([^}]*)\}", ln):
        refs.setdefault(m.group(1), []).append(i)
    for m in re.finditer(r"\\cite\{([^}]*)\}", ln):
        for k in m.group(1).split(","):
            cites.append((k.strip(), i))
    for m in re.finditer(r"\\bibitem\{([^}]*)\}", ln):
        bibitems.append(m.group(1).strip())

print("=== LABELS ===")
for k, v in sorted(labels.items()):
    print(f"  {k:16s} L{v}  refs={refs.get(k, [])}")
print("=== REFS with no label ===")
for k, v in sorted(refs.items()):
    if k not in labels:
        print(f"  !! {k} used at L{v}")
print("=== LABELS never referenced ===")
for k, v in sorted(labels.items()):
    if k not in refs:
        print(f"  !! {k} at L{v}")

print("=== CITE / BIBITEM ===")
print(f"  cites={len(cites)} unique={len(set(c[0] for c in cites))} bibitems={len(bibitems)}")
for k, i in cites:
    if k not in bibitems:
        print(f"  !! cite {k} at L{i} has no bibitem")
for k in bibitems:
    if k not in set(c[0] for c in cites):
        print(f"  !! bibitem {k} never cited")

print("=== NUMBERS BY TOKEN (numeric, with unit if adjacent) ===")
NUM = re.compile(r"([0-9]+(?:\.[0-9]+)?)\s*(\\,)?(m/s|km/h|Hz|MB|N|frames|frame|s|mm|m|\\%)?")
seen = {}
for i, ln in enumerate(lines, 1):
    if ln.strip().startswith("%"):
        continue
    for m in NUM.finditer(ln):
        tok = m.group(1)
        unit = m.group(3) or ""
        if not unit and tok in ("0", "1", "2", "3", "4", "5", "6", "7", "8", "9", "60", "20", "256", "202", "200"):
            continue
        seen.setdefault(tok, []).append((i, unit))

print(f"  distinct numeric tokens: {len(seen)}")
for tok in sorted(seen, key=lambda t: (len(t), t)):
    occ = seen[tok]
    units = sorted(set(u for _, u in occ))
    print(f"  {tok:10s} units={units} lines={[i for i, _ in occ]}")
