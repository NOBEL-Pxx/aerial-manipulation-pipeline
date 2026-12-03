# -*- coding: utf-8 -*-
"""Round 14 (v15c): tighten the abstract claim, add the shipped per-step dump."""
import io
from pathlib import Path

TEX = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.tex')

PAIRS = [
    ("Keeping the checker instead certifies a 0.88\\,m corridor, not the body, yet the cause is the evidence: all "
     "64 of its dangerous \\textsc{clear}s rest on cells carved free inside the box, and withdrawing those labels "
     "turns every one of them \\textsc{undecidable} and the run into a stop without contact.",
     "Keeping the checker instead certifies a 0.88\\,m corridor, not the body; there the error is the evidence "
     "itself---all 64 of its dangerous \\textsc{clear}s rest on cells carved free inside the box, withdrawing "
     "those labels turns every one \\textsc{undecidable}, and the run becomes a stop without contact."),
    ("Frequency is not the medicine: checking a map that cannot answer exhausted the streak, while keeping the "
     "checker would have left the per-tick gate alive at the arm.",
     "Frequency is not the medicine: checking a map that cannot answer exhausted the streak; keeping the checker "
     "would have left a live gate at the arm."),
    ("4.9\\,cm of skin, no contact frame.",
     "4.9\\,cm of skin, no contact frame. The re-flight ships as a per-step dump: 3{,}486 frames, 165 map deltas, "
     "141 decisions."),
]

with io.open(TEX, 'r', encoding='utf-8', newline='') as fh:
    text = fh.read()
for i, (old, new) in enumerate(PAIRS):
    assert text.count(old) == 1, 'anchor %d count %d' % (i, text.count(old))
    text = text.replace(old, new)
with io.open(TEX, 'w', encoding='utf-8', newline='') as fh:
    fh.write(text)
print('bytes:', TEX.stat().st_size)
