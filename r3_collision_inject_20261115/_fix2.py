import pathlib, sys
P = pathlib.Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\add_contract.tex")
t = P.read_text(encoding="utf-8")
pairs = [
 ("Seven symbols are new.", "Several symbols are new."),
 ("requires the cells within $\\epsilon$ of the path to be known-clear",
  "requires the ball of radius $r_{\\mathrm{env}}+\\epsilon$ about the path to be known-clear"),
]
for old, new in pairs:
    if t.count(old) != 1:
        sys.exit("count %d for %s" % (t.count(old), old[:40]))
    t = t.replace(old, new)
P.write_text(t, encoding="utf-8")
print("ok")
