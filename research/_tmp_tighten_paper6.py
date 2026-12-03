from pathlib import Path

TEX = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.tex')
with open(TEX, encoding='utf-8', newline='') as handle:
    text = handle.read()

pairs = [
 ("\\emph{Internal}: input domains, not a renderer, on a deterministic sample. \\emph{External}: "
  "one scene, one box, contact as ``touched the world'', one gate audited.",
  "\\emph{Internal}: input domains, not a renderer, on a deterministic sample. \\emph{External}: "
  "one scene, one box, one gate audited, contact as a proxy."),

 ("The pass below is therefore attributable to a live checker reading mapped cells, and that is "
  "also its limit: it tests a box that becomes observable, not one that stays invisible "
  "(Sec.~\\ref{sec:silence}).",
  "The pass is therefore attributable to a live checker reading mapped cells, and that is its "
  "limit: it tests a box that becomes observable (Sec.~\\ref{sec:silence})."),

 ("A certificate never revisited is not, here, the hazard: the leg boundary re-certifies, and "
  "sufficed to see an obstacle appearing 12\\,m out---the least frequent checker produced the "
  "only safe pass.",
  "A certificate never revisited is not, here, the hazard: the leg boundary re-certifies and "
  "still saw an obstacle appear 12\\,m out---the least frequent checker produced the only safe "
  "pass."),

 ("two factors.} The box returns no depth and the band is $\\pm20$\\,m;",
  "two factors:} no depth from the box, and a band of $\\pm20$\\,m;"),
]

for old, new in pairs:
    n = text.count(old)
    assert n == 1, (old[:50], n)
    text = text.replace(old, new)

with open(TEX, 'w', encoding='utf-8', newline='') as handle:
    handle.write(text)

print('ok; bytes =', TEX.stat().st_size)
