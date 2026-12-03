import re, zlib
from pathlib import Path

p = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.pdf")
raw = p.read_bytes()
texts = []
for m in re.finditer(rb"stream\r?\n", raw):
    s = m.end()
    e = raw.find(b"endstream", s)
    if e < 0:
        continue
    try:
        d = zlib.decompress(raw[s:e])
    except Exception:
        continue
    texts.append(d.decode("latin-1", "ignore"))
blob = "\n".join(texts)
for tok in ["TABLE I", "TABLE II", "Threshold sweep", "condition A", "S2 alarm"]:
    print(tok, "->", blob.count(tok))
print("len", len(blob))
