# -*- coding: utf-8 -*-
"""Round 13 (v14): folded guarded paragraph with corridor-vs-envelope scope, phase
split and the false-free ablation; limitation 4 re-scoped to the 3 m tube."""
import io
from pathlib import Path

TEX = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.tex')

OLD_PARA = (
    "Keeping the checker is the branch the grid does not fly, so it was flown separately under a two-tier "
    "rule applied to each 0.4\\,s step: release only if the corridor ahead (0.88\\,m at 0.5\\,m/s, 1.33\\,m at "
    "1\\,m/s) is known-free and no cell in the $\\pm0.55$\\,m envelope is occupied; a refusal holds the step, "
    "re-observes from four yaw offsets, and ends the run after 3\\,s without a release. The visible box stops at "
    "0.877\\,m centre clearance---0.627\\,m of gap against 0.273\\,m of braking need at 0.485\\,m/s---24.599\\,m "
    "flown, no contact: 122 of 130 queries clear, the last eight refused on cells marked occupied. The invisible "
    "box costs 77.6\\,m and 1{,}596 contact frames, now per decision: the logged deltas replay exactly over 450 "
    "step queries, 82 envelopes and 66 corridors reaching the barrier, 64 of them released as \\textsc{clear}---"
    "the first 1.3\\,s before contact---on cells carving had labelled free; both refusals released on "
    "re-observation. Contact is a slide, not an impact: the root holds 0.2500\\,m from the face, its own radius, "
    "for 26.6\\,s and 5.51\\,m of travel, at a median 3.7\\,N over the 200 stored force records, one 46.7\\,N "
    "transient. Where the sensor returns nothing, the map fills the void with free labels, and a gate that trusts "
    "labels has nothing to refuse."
)

NEW_PARA = (
    "Keeping the checker is the branch the grid does not fly, so it was flown separately under a two-tier "
    "rule applied at each 0.4\\,s step: the sampled corridor of the body centre ahead (0.88\\,m at 0.5\\,m/s, "
    "1.33\\,m at 1\\,m/s) must be known-free, and no cell within a $\\pm0.55$\\,m ring may be occupied. Unknown "
    "cells in that ring are logged \\emph{unverified} and do not veto---376 of 448 \\textsc{clear} decisions "
    "carried them, mean 2.7, max 15---so the rule certifies the centre path, not the swept body: Def.~1 "
    "containment is met on the corridor and not on the ring. A refusal holds the step, re-observes from four "
    "yaw offsets, and ends the run after 3\\,s. The visible box stops at 0.877\\,m centre clearance---0.627\\,m "
    "of gap against 0.273\\,m of braking need at 0.485\\,m/s---24.599\\,m flown, no contact, the last eight of "
    "130 queries refused on occupied cells. The invisible box costs 77.6\\,m and 1{,}596 contact frames, and "
    "the failure is now per decision: the deltas replay over 450 queries, 66 corridors reach the barrier, "
    "64 released \\textsc{clear}---13 before the first contact, the earliest 5.2\\,s ahead and the last "
    "0.35\\,s, 51 more while sliding---on cells carving had labelled free. Contact is a slide, not an impact: "
    "the root holds 0.2500\\,m from the face, its own radius, for 26.6\\,s and 5.51\\,m of travel, at a median "
    "3.7\\,N over the 200 stored force records. Withdrawing those free labels and holding everything else fixed "
    "turns all 64 to \\textsc{undecidable}, and the same run then halts with 1{,}596 contact frames becoming "
    "zero and 0.30\\,m of centre clearance left: the misinformation, not the rule, was load-bearing. Where the "
    "sensor returns nothing the map fills the void with free labels, and a gate that trusts labels has "
    "nothing to refuse."
)

OLD_LIM = ("\\item \\textbf{The isolating certificate is not constructible here.} No tube is both fully "
           "covered and wholly false-free: of 3{,}426 poses the 79 whose tube held the box kept 29--39 "
           "unknown cells (best 0.628).")
NEW_LIM = ("\\item \\textbf{The isolating certificate needs a short corridor.} No 3\\,m tube is both fully "
           "covered and wholly false-free: of 3{,}426 poses the 79 whose tube held the box kept 29--39 "
           "unknown cells (best 0.628). The guarded corridors are that object at 0.88\\,m, not at 3\\,m, and "
           "they certify the centre path only.")

with io.open(TEX, 'r', encoding='utf-8', newline='') as fh:
    text = fh.read()
for i, (old, new) in enumerate(((OLD_PARA, NEW_PARA), (OLD_LIM, NEW_LIM))):
    assert text.count(old) == 1, 'anchor %d not unique' % i
    text = text.replace(old, new)
with io.open(TEX, 'w', encoding='utf-8', newline='') as fh:
    fh.write(text)
print('bytes:', TEX.stat().st_size, 'bare LF:', text.count('\n') - text.count('\r\n'))
