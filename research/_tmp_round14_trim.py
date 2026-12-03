# -*- coding: utf-8 -*-
"""Round 13 (v14b): reclaim ~10 lines on page 8 by tightening four passages."""
import io
from pathlib import Path

TEX = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.tex')

PAIRS = [
    # contact sentence
    ("Contact is a slide, not an impact: "
     "the root holds 0.2500\\,m from the face, its own radius, for 26.6\\,s and 5.51\\,m of travel, at a median "
     "3.7\\,N over the 200 stored force records.",
     "Contact is a slide, not an impact: 26.6\\,s of travel along the face, 5.51\\,m, the root held at "
     "0.2500\\,m---its own radius---median 3.7\\,N over the 200 stored force records."),
    # bounded wait paragraph
    ("Bounded wait, re-flown with the barrier, buys no availability either: three holds at coverage 0.372, "
     "0.346, 0.333 with the anchor creeping 0.13\\,m per cycle, a fourth decision exhausted, and a fail-closed "
     "halt 0.383\\,m \\emph{nearer} the box than the plain stop, three seconds later. Waiting cannot manufacture "
     "evidence a sensor does not receive.",
     "Bounded wait buys no availability either: three holds at coverage 0.372, 0.346, 0.333, a fourth decision "
     "exhausted, and a fail-closed halt 0.383\\,m \\emph{nearer} the box than the plain stop. Waiting cannot "
     "manufacture evidence a sensor does not receive."),
    # VI-D tail
    ("Fig.~\\ref{fig:timeline} puts this on a log axis; panel~(c) splits nineteen decisions at $C_{\\min}=0.40$---"
     "all \\textsc{undecidable} below, all definite above, so coverage decides whether there is a verdict, not "
     "which one.",
     "Fig.~\\ref{fig:timeline} puts this on a log axis; panel~(c) splits nineteen decisions at $C_{\\min}=0.40$---"
     "all \\textsc{undecidable} below, all definite above."),
    # narrowings tail
    ("keeping the checker would have left the per-tick gate alive at the arm, which the paragraph below flies.",
     "keeping the checker would have left the per-tick gate alive at the arm."),
    # limitation 2 tail
    ("the positive verdict fires only off-route, on 38 decisions, all correct at 2.26--4.65\\,m.",
     "the positive verdict fires only off-route, on 38 decisions, all correct."),
]

with io.open(TEX, 'r', encoding='utf-8', newline='') as fh:
    text = fh.read()
for i, (old, new) in enumerate(PAIRS):
    assert text.count(old) == 1, 'anchor %d not unique' % i
    text = text.replace(old, new)
with io.open(TEX, 'w', encoding='utf-8', newline='') as fh:
    fh.write(text)
print('bytes:', TEX.stat().st_size)
