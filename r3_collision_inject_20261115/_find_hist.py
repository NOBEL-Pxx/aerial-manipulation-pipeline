import pathlib, re

base = pathlib.Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115")
pat = re.compile(r"\b(previous|earlier|prior draft|last revision|this revision|revised|revision|version)\b", re.I)
for name in ("main.tex", "add_contract.tex", "add_identify.tex"):
    p = base / name
    if not p.exists():
        continue
    t = p.read_text(encoding="utf-8")
    for m in pat.finditer(t):
        snippet = t[max(0, m.start() - 110): m.start() + 130].replace("\n", " ")
        print(name, m.start(), repr(snippet))
