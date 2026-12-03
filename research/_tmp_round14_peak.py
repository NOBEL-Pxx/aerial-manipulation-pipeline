# -*- coding: utf-8 -*-
"""Round 13 (v14f): restore the peak force (the reviewer asked what 46.7 N was) and
fix the tense in the narrowings sentence."""
import io
from pathlib import Path

TEX = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.tex')

PAIRS = [
    ("the leg boundary re-certifies and still met an obstacle appearing 12\\,m out",
     "the leg boundary re-certifies and still meets an obstacle appearing 12\\,m out"),
    ("Contact is a slide: 26.6\\,s, 5.51\\,m along the face at 0.2500\\,m centre clearance, median 3.7\\,N.",
     "Contact is a slide: 26.6\\,s, 5.51\\,m along the face at 0.2500\\,m centre clearance, median 3.7\\,N over "
     "the 200 stored force records, one 46.7\\,N peak."),
]

with io.open(TEX, 'r', encoding='utf-8', newline='') as fh:
    text = fh.read()
for i, (old, new) in enumerate(PAIRS):
    assert text.count(old) == 1, 'anchor %d count %d' % (i, text.count(old))
    text = text.replace(old, new)
with io.open(TEX, 'w', encoding='utf-8', newline='') as fh:
    fh.write(text)
print('bytes:', TEX.stat().st_size)
