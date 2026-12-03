# -*- coding: utf-8 -*-
"""Round 13c: reclaim the last two lines of page 8."""
import io
from pathlib import Path

TEX = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.tex')

PAIRS = [
    ("\\item \\textbf{Wait, braking, and the run that was never alive.} Bounded wait ends 0.383\\,m nearer the box "
     "than the plain stop, and $vT+v^2/2a\\approx0.81$--$1.41$\\,m fits inside 24.9\\,m: feasible, not invariant "
     "(Sec.~\\ref{sec:validity}).",
     "\\item \\textbf{Wait and braking.} Bounded wait ends 0.383\\,m nearer the box than the plain stop; "
     "$vT+v^2/2a\\approx0.81$--$1.41$\\,m fits inside 24.9\\,m---feasible, not invariant (Sec.~\\ref{sec:validity})."),
    ("\\emph{Internal}: one deterministic sample, input domains not a renderer. \\emph{External}: one scene, one box, "
     "one gate, contact as a proxy.",
     "\\emph{Internal}: one sample, input domains not a renderer. \\emph{External}: one scene, one box, one gate."),
]

with io.open(TEX, 'r', encoding='utf-8', newline='') as fh:
    text = fh.read()
for i, (old, new) in enumerate(PAIRS):
    assert text.count(old) == 1, 'anchor %d not unique' % i
    text = text.replace(old, new)
with io.open(TEX, 'w', encoding='utf-8', newline='') as fh:
    fh.write(text)
print('bytes:', TEX.stat().st_size, 'bare LF:', text.count('\n') - text.count('\r\n'))
