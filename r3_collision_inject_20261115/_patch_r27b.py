from pathlib import Path

ROOT = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115")
p = ROOT / "main.tex"
t = p.read_text(encoding="utf-8")

def rep(old, new):
    global t
    assert t.count(old) == 1, ("not unique", old[:70], t.count(old))
    t = t.replace(old, new)

rep(
    "test. That is a property of this implementation---the cells a certificate adds can be updated incrementally---while the useful half",
    "test. The useful half",
)

rep(
    "leaving and does not. That figure is a lattice\nreading",
    "leaving and does not.\n\nThat figure is a lattice reading",
)

rep(
    "containment audit isolates. The certificate those six held",
    "containment audit isolates.\n\nThe certificate those six held",
)

rep(
    "alive at the 0.13\\,m/s of the recorded\nstates, a speed no fixture covers",
    "alive at the 0.128--0.134\\,m/s of those states, a speed no fixture covers",
)

p.write_text(t, encoding="utf-8")
print("ok", len(t))
