import re, sys, pathlib

p = pathlib.Path(sys.argv[1])
src = p.read_text(encoding="utf-8")

labels = set(re.findall(r"\\label\{([^}]+)\}", src))
refs = re.findall(r"\\(?:ref|eqref)\{([^}]+)\}", src)
cites = re.findall(r"\\cite\{([^}]+)\}", src)
bibitems = set(re.findall(r"\\bibitem\{([^}]+)\}", src))

print("labels:", len(labels), sorted(labels))
print("refs:", len(refs))
missing = sorted(set(refs) - labels)
print("REF -> missing label:", missing if missing else "none")

cited = set()
for c in cites:
    cited.update(x.strip() for x in c.split(","))
print("cite keys:", len(cited), sorted(cited))
print("cite -> missing bibitem:", sorted(cited - bibitems) if cited - bibitems else "none")
print("bibitem never cited:", sorted(bibitems - cited) if bibitems - cited else "none")
unused = sorted(labels - set(refs))
print("label never referenced:", unused if unused else "none")

# 检查 Proposition / Corollary 编号是否连续
props = re.findall(r"\\textbf\{(Proposition|Corollary)\s*(\d?)\s*\(([^)]*)\)\}", src)
print("numbered blocks:", props)
