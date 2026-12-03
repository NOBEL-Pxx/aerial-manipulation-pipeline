# -*- coding: utf-8 -*-
"""Round 13d: make the corridor horizon and the 450/82/66/64 accounting exact."""
import io
from pathlib import Path

TEX = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.tex')

PAIRS = [
    ("release only if the 0.88\\,m corridor ahead is known-free",
     "release only if the corridor ahead (0.88\\,m at 0.5\\,m/s, 1.33\\,m at 1\\,m/s) is known-free"),
    ("The invisible box costs 77.6\\,m and 1{,}596 contact frames, now per decision: replaying the map "
     "deltas reproduces all 452, and 64 \\textsc{clear} decisions certified a corridor lying inside the barrier, "
     "the first 1.3\\,s before contact, on cells carving had labelled free; two steps were refused and both "
     "released on re-observation.",
     "The invisible box costs 77.6\\,m and 1{,}596 contact frames, now per decision: the logged deltas replay "
     "exactly over 450 step queries, 82 envelopes and 66 corridors reaching the barrier, 64 of them released as "
     "\\textsc{clear}---the first 1.3\\,s before contact---on cells carving had labelled free; both refusals "
     "released on re-observation."),
]

with io.open(TEX, 'r', encoding='utf-8', newline='') as fh:
    text = fh.read()
for i, (old, new) in enumerate(PAIRS):
    assert text.count(old) == 1, 'anchor %d not unique' % i
    text = text.replace(old, new)
with io.open(TEX, 'w', encoding='utf-8', newline='') as fh:
    fh.write(text)
print('bytes:', TEX.stat().st_size, 'bare LF:', text.count('\n') - text.count('\r\n'))
