from pathlib import Path

TEX = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.tex')
with open(TEX, encoding='utf-8', newline='') as handle:
    text = handle.read()

pairs = [
 ("\\caption{An audit protocol. Rows 1, 2, 4 and 5 are computable from the query and event log "
  "alone; row 3 needs ground truth and row 6 needs dynamics. $v$ is speed at the stop decision, "
  "$T$ the decision period, $a$ available deceleration, over $a\\in\\{1.5,3,6\\}$\\,m/s$^2$.}",
  "\\caption{An audit protocol. Rows 1, 2, 4 and 5 use the query and event log only; rows 3 and 6 "
  "need ground truth and dynamics. $v$ is speed at the stop decision, $T$ the decision period, "
  "$a$ available deceleration over $a\\in\\{1.5,3,6\\}$\\,m/s$^2$.}"),

 ("The diagnosis reduces to six quantities (Table~\\ref{tab:audit}): five are queries over a log "
  "the gate already writes, the sixth needs an oracle (Prop.~1). None is sufficient for safety "
  "and none alone convicts a trajectory: each is a contract violation, the direction a "
  "diagnostic needs.",
  "The diagnosis reduces to six quantities (Table~\\ref{tab:audit}): five are log queries, the "
  "sixth needs an oracle (Prop.~1). None suffices for safety and none alone convicts a "
  "trajectory: each is a contract violation, the direction a diagnostic needs."),

 ("Space a criterion does not know must return \\textsc{undecidable}, and that verdict must "
  "survive to consumption",
  "Space a criterion does not know must return \\textsc{undecidable}, and survive to "
  "consumption"),
]

for old, new in pairs:
    n = text.count(old)
    assert n == 1, (old[:50], n)
    text = text.replace(old, new)

with open(TEX, 'w', encoding='utf-8', newline='') as handle:
    handle.write(text)

print('ok; bytes =', TEX.stat().st_size)
