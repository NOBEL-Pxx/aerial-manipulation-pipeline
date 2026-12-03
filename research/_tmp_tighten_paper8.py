from pathlib import Path

TEX = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.tex')
with open(TEX, encoding='utf-8', newline='') as handle:
    text = handle.read()

pairs = [
 # widen the obligation column so "Containment"/"Independence" stop hyphenating
 ("\\begin{tabular}{@{}p{1.75cm}p{4.35cm}l@{}}",
  "\\begin{tabular}{@{}p{1.95cm}p{4.15cm}l@{}}"),
 # give Fig. 5 back some width now that the table is tighter
 ("width=0.40\\columnwidth", "width=0.45\\columnwidth"),
]

for old, new in pairs:
    n = text.count(old)
    assert n == 1, (old[:50], n)
    text = text.replace(old, new)

with open(TEX, 'w', encoding='utf-8', newline='') as handle:
    handle.write(text)

print('ok; bytes =', TEX.stat().st_size)
