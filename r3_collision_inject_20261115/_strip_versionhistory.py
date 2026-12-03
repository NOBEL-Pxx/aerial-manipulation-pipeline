import pathlib, re

f = pathlib.Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\add_contract.tex")
t = f.read_text(encoding="utf-8")

pairs = [
    ("a type error the earlier form carried",
     "a type error a state-path formulation invites"),
    ("The previous version's replacement branch, \\textsc{CertifiedReplan}, required only that a permitted trajectory exist:",
     "A branch written as \\textsc{CertifiedReplan} requires only that a permitted trajectory exist:"),
    ("The earlier form wrote the predicate on the path that was flown,",
     "Writing the predicate on the path that is flown,"),
    ("the earlier form certified the path and then permitted the execution to leave it by $\\epsilon$, which is that gap spent on an error the flight actually carries",
     "certifying only the path and then permitting the execution to leave it by $\\epsilon$ spends that gap on an error the flight actually carries"),
]
for old, new in pairs:
    n = t.count(old)
    print(n, old[:60])
    assert n == 1, old[:60]
    t = t.replace(old, new)

assert not re.search(r"(previous|earlier)\s+(version|form)", t), re.findall(r"(previous|earlier)\s+(version|form)", t)
f.write_text(t, encoding="utf-8")
print("written, chars", len(t))
