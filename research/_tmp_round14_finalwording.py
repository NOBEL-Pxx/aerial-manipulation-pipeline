# -*- coding: utf-8 -*-
"""Round 13 (v14g): make the column-break sentence self-contained and restore the
streak clause in the narrowings paragraph."""
import io
from pathlib import Path

TEX = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.tex')

PAIRS = [
    ("Fig.~\\ref{fig:timeline} puts this on a log axis; panel~(c) splits nineteen decisions at "
     "$C_{\\min}=0.40$---all \\textsc{undecidable} below, all definite above.",
     "Fig.~\\ref{fig:timeline} puts this on a log axis. Panel~(c) splits nineteen decisions at "
     "$C_{\\min}=0.40$: all \\textsc{undecidable} below, all definite above."),
    ("Frequency is not the medicine: keeping the checker would have left the per-tick gate alive at the arm.",
     "Frequency is not the medicine: checking a map that cannot answer exhausted the streak, while keeping "
     "the checker would have left the per-tick gate alive at the arm."),
]

with io.open(TEX, 'r', encoding='utf-8', newline='') as fh:
    text = fh.read()
for i, (old, new) in enumerate(PAIRS):
    assert text.count(old) == 1, 'anchor %d count %d' % (i, text.count(old))
    text = text.replace(old, new)
with io.open(TEX, 'w', encoding='utf-8', newline='') as fh:
    fh.write(text)
print('bytes:', TEX.stat().st_size)
