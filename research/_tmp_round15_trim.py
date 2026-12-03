# -*- coding: utf-8 -*-
"""Round 14 (v15b): recover five lines lost to the new evidence."""
import io
from pathlib import Path

TEX = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.tex')

PAIRS = [
    ("A refusal holds the step, re-observes from four yaw offsets, and ends the run after 3\\,s.",
     "A refusal holds the step and re-observes from four yaw offsets."),
    ("24.599\\,m flown, no contact, the last eight of 130 queries refused on occupied cells.",
     "24.599\\,m flown, no contact, its last eight queries refused on occupied cells."),
    ("51 while sliding---on cells carving had labelled free.",
     "51 while sliding."),
    ("and the box is cleared by 3.42\\,m, inspection completed to 0.047\\,m.",
     "and the box is cleared by 3.42\\,m."),
    ("Two criteria on one memory are one measurement reported twice: a separate implementation catches a bad "
     "plan, a differently-sourced observation a bad map.",
     "Two criteria on one memory are one measurement reported twice."),
    ("Contact is late but not a representation, and a clearance number without a coverage figure claims a region "
     "nobody looked at.",
     "Contact is late but not a representation; a clearance number without coverage claims a region nobody "
     "looked at."),
    ("\\item \\textbf{Wait and braking.} Bounded wait, three holds at coverage 0.372, 0.346, 0.333, ends 0.383\\,m "
     "nearer the box than the plain stop: waiting cannot manufacture evidence.",
     "\\item \\textbf{Wait and braking.} Bounded wait ends 0.383\\,m nearer the box than the plain stop: waiting "
     "cannot manufacture evidence."),
]

with io.open(TEX, 'r', encoding='utf-8', newline='') as fh:
    text = fh.read()
for i, (old, new) in enumerate(PAIRS):
    assert text.count(old) == 1, 'anchor %d count %d' % (i, text.count(old))
    text = text.replace(old, new)
with io.open(TEX, 'w', encoding='utf-8', newline='') as fh:
    fh.write(text)
print('bytes:', TEX.stat().st_size)
