from pathlib import Path

TEX = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.tex')
with open(TEX, encoding='utf-8', newline='') as handle:
    text = handle.read()

pairs = [
 ("Frequency is not the medicine: checking more often against a map that cannot answer is what "
  "exhausted the streak, and the comparison is a cadence against a fallback that removes the "
  "checker---with one that kept it, the per-tick gate would have been alive at the arm. The "
  "paragraph below flies that case.",
  "Frequency is not the medicine: checking more often against a map that cannot answer is what "
  "exhausted the streak; with a fallback that keeps the checker, the per-tick gate would have "
  "been alive at the arm, and the paragraph below flies that case."),

 ("Waiting cannot manufacture evidence a sensor does not receive, and this hold moved, so the "
  "waits spent margin.",
  "Waiting cannot manufacture evidence a sensor does not receive."),

 ("\\emph{Internal}: input domains, not a renderer; the sample is deterministic. \\emph{External}: "
  "one scene, one box, contact as ``touched the world'', one gate audited.",
  "\\emph{Internal}: input domains, not a renderer, on a deterministic sample; \\emph{external}: "
  "one scene, one box, contact as ``touched the world'', one gate audited."),

 ("Bounded wait ends 0.383\\,m nearer the box than the plain stop (Sec.~\\ref{sec:validity}); the "
  "stop is feasible, not invariant: $vT+v^2/2a\\approx0.81$--$1.41$\\,m fits inside 24.9\\,m, "
  "but the wait spends margin and no invariant set is claimed.",
  "Bounded wait ends 0.383\\,m nearer the box than the plain stop, and $vT+v^2/2a\\approx0.81$"
  "--$1.41$\\,m fits inside 24.9\\,m: feasible, not invariant (Sec.~\\ref{sec:validity})."),

 ("width=0.345\\textwidth", "width=0.32\\textwidth"),
 ("width=0.365\\textwidth", "width=0.335\\textwidth"),
]

for old, new in pairs:
    n = text.count(old)
    assert n == 1, (old[:50], n)
    text = text.replace(old, new)

with open(TEX, 'w', encoding='utf-8', newline='') as handle:
    handle.write(text)

print('ok; bytes =', TEX.stat().st_size, 'bare LF =', text.count('\n') - text.count('\r\n'))
