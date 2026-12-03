from pathlib import Path

p = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.tex")
t = p.read_text(encoding="utf-8")

edits = [
    ("its discrete-to-continuous gap is bounded at the station step,",
     "its discrete-to-continuous gap is bounded at the station step and, at frame level, closed by the segment test above,"),
    ("22{,}355", "29{,}719"),                       # two occurrences
    ("108 times inside the 16.67\\,ms control step.",
     "108 of which carry a certificate switch---an event count and not a deadline-overrun "
     "count, since no scheduler log exists here; the step is 16.67\\,ms."),
]

for old, new in edits:
    n = t.count(old)
    print(n, "|", old[:60])
    assert n >= 1, "missing: " + old
    t = t.replace(old, new)

assert "\\end{document}" in t
assert t.count("\\end{document}") == 1
p.write_text(t, encoding="utf-8")
i = t.find("108 of which carry")
print(repr(t[i - 140:i + 200]))
print("chars", len(t))
