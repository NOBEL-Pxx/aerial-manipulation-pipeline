from pathlib import Path

TEX = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.tex')
with open(TEX, encoding='utf-8', newline='') as handle:
    text = handle.read()

pairs = [
 ("The trajectories diverge before the barrier: the perception-enabled vehicle leaves the planned "
  "line 4\\,m early, on what it had mapped, and clears the north face by 3.42\\,m; the other holds "
  "the line and crosses at 0.25\\,m---each a correct answer to its own input.",
  "The trajectories diverge before the barrier: the perception-enabled vehicle leaves the planned "
  "line 4\\,m early and clears the north face by 3.42\\,m; the other holds the line and crosses at "
  "0.25\\,m---each a correct answer to its own input."),

 ("The diagnosis reduces to six quantities (Table~\\ref{tab:audit}). Five are queries over a log "
  "the gate already writes; the sixth, map truth, needs ground truth, so only an oracle-assisted "
  "audit can run it (Prop.~1). None is sufficient for safety and none alone convicts a "
  "trajectory: each is a contract violation, the direction a diagnostic needs.",
  "The diagnosis reduces to six quantities (Table~\\ref{tab:audit}): five are queries over a log "
  "the gate already writes, the sixth needs an oracle (Prop.~1). None is sufficient for safety "
  "and none alone convicts a trajectory: each is a contract violation, the direction a "
  "diagnostic needs."),

 ("so it was flown separately, with a two-tier rule: a leg is released only if its corridor is "
  "fully known-free and its envelope holds no occupied cell, and a refused permit halts rather "
  "than disables.",
  "so it was flown separately under a two-tier rule: release only if the corridor is fully "
  "known-free and the envelope holds no occupied cell, and a refused permit halts rather than "
  "disables."),
]

for old, new in pairs:
    n = text.count(old)
    assert n == 1, (old[:50], n)
    text = text.replace(old, new)

with open(TEX, 'w', encoding='utf-8', newline='') as handle:
    handle.write(text)

print('ok; bytes =', TEX.stat().st_size)
