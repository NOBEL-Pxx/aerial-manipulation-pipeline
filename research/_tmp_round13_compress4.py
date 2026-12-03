# -*- coding: utf-8 -*-
"""Round 13e: reclaim two lines on page 8 by tightening Limitations 2 and 3."""
import io
from pathlib import Path

TEX = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.tex')

PAIRS = [
    ("The force channel is logged but no controller logic reads it, so whether a detected contact would prevent "
     "the mission is untested;",
     "The force channel is logged, never read, so contact mitigation is untested;"),
    ("\\item \\textbf{The false certificate takes two factors:} no depth from the box, and a band of $\\pm20$\\,m; "
     "with depth present the same band passes at 3.42\\,m, without it the map stays empty---absence against false "
     "evidence.",
     "\\item \\textbf{The false certificate takes two factors:} no depth from the box, and a $\\pm20$\\,m band; with "
     "depth the band passes at 3.42\\,m, without it the map stays empty."),
]

with io.open(TEX, 'r', encoding='utf-8', newline='') as fh:
    text = fh.read()
for i, (old, new) in enumerate(PAIRS):
    assert text.count(old) == 1, 'anchor %d not unique' % i
    text = text.replace(old, new)
with io.open(TEX, 'w', encoding='utf-8', newline='') as fh:
    fh.write(text)
print('bytes:', TEX.stat().st_size, 'bare LF:', text.count('\n') - text.count('\r\n'))
