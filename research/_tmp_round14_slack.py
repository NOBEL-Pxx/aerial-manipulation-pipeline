# -*- coding: utf-8 -*-
"""Round 13 (v14e): last two lines of slack - tighten four short spans."""
import io
from pathlib import Path

TEX = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.tex')

PAIRS = [
    ("The invisible box costs 77.6\\,m and 1{,}596 contact frames: the deltas replay over 450 queries, "
     "66 corridors reach the barrier, 64 released \\textsc{clear}",
     "The invisible box costs 77.6\\,m and 1{,}596 contact frames: over 450 replayed queries, 66 corridors reach "
     "the barrier, 64 released \\textsc{clear}"),
    ("Contact is a slide: 26.6\\,s along the face, 5.51\\,m at 0.2500\\,m centre clearance, median 3.7\\,N over "
     "200 stored force records.",
     "Contact is a slide: 26.6\\,s, 5.51\\,m along the face at 0.2500\\,m centre clearance, median 3.7\\,N."),
    ("None suffices for safety and none alone convicts a trajectory: each is a contract violation, the "
     "direction a diagnostic needs.",
     "None suffices and none alone convicts: each is a contract violation, the direction a diagnostic needs."),
    ("the positive verdict fires only off-route, on 38 decisions, all correct.",
     "the positive verdict fires only off-route, all 38 correct."),
]

with io.open(TEX, 'r', encoding='utf-8', newline='') as fh:
    text = fh.read()
for i, (old, new) in enumerate(PAIRS):
    assert text.count(old) == 1, 'anchor %d count %d' % (i, text.count(old))
    text = text.replace(old, new)
with io.open(TEX, 'w', encoding='utf-8', newline='') as fh:
    fh.write(text)
print('bytes:', TEX.stat().st_size)
