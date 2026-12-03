from pathlib import Path

TEX = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.tex')
with open(TEX, encoding='utf-8', newline='') as handle:
    text = handle.read()

pairs = [
 ("The box returns no depth and the band is widened to $\\pm20$\\,m;",
  "The box returns no depth and the band is $\\pm20$\\,m;"),
 ("The vehicle is not stopped, so whether a detected contact would prevent the mission is "
  "untested; the gate's positive verdict fires only off-route",
  "The vehicle is never stopped, so whether a detected contact would prevent the mission is "
  "untested; the positive verdict fires only off-route"),
 ("\\emph{Internal}: input domains, not a renderer, on a deterministic sample; \\emph{external}: "
  "one scene, one box, contact as ``touched the world'', one gate audited.",
  "\\emph{Internal}: input domains, not a renderer, on a deterministic sample. \\emph{External}: "
  "one scene, one box, contact as ``touched the world'', one gate audited."),
 ("A tube at once fully covered and wholly false-free would separate correctness from coverage",
  "A tube both fully covered and wholly false-free would separate correctness from coverage"),
 ("width=0.47\\columnwidth", "width=0.40\\columnwidth"),
 ("width=0.32\\textwidth", "width=0.31\\textwidth"),
]

for old, new in pairs:
    n = text.count(old)
    assert n == 1, (old[:50], n)
    text = text.replace(old, new)

with open(TEX, 'w', encoding='utf-8', newline='') as handle:
    handle.write(text)

print('ok; bytes =', TEX.stat().st_size)
