# -*- coding: utf-8 -*-
"""Round 13 edit: make the v2 paragraph state the implemented semantics and
the query-level evidence; fix the Table V source count in the body text."""
import io
import shutil
from pathlib import Path

TEX = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.tex')
BAK = TEX.with_suffix('.tex.bak_round13_20261119')

OLD_PARA = (
    "Keeping the checker is the branch the grid does not fly, so it was flown separately under a two-tier rule: "
    "release only if the corridor is fully known-free and the envelope holds no occupied cell, and a refused permit "
    "halts rather than disables. On the visible box it halts 0.877\\,m before the face---24.599\\,m flown, no contact, "
    "122 \\textsc{clear} of 138 queries. On the invisible box it is indistinguishable from the disabled gate---450 of 452 "
    "\\textsc{clear}, 77.6\\,m flown, 1{,}596 contact frames, 46.7\\,N peak---because the barrier never enters the depth image "
    "(Sec.~\\ref{sec:silence}). The rule converts removal into refusal and buys the visible case; where the sensor returns "
    "nothing there is nothing to refuse."
)

NEW_PARA = (
    "Keeping the checker is the branch the grid does not fly, so it was flown separately under a two-tier rule applied "
    "to each 0.4\\,s step---release only if the 0.88\\,m corridor ahead is known-free and no cell in the $\\pm0.55$\\,m "
    "envelope is occupied; a refusal holds the step, re-observes from four yaw offsets, and ends the run after 3\\,s "
    "without a release. On the visible box it stops with 0.877\\,m centre clearance, 0.627\\,m of gap left after a "
    "0.703\\,m stop from 0.485\\,m/s against a 0.273\\,m braking need; 24.599\\,m flown, no contact, and the eight refused "
    "steps that end the run all read cells the box had marked occupied. The invisible box costs 77.6\\,m and 1{,}596 "
    "contact frames, and the account is now per decision: replaying the logged map deltas reproduces all 452, and 64 "
    "\\textsc{clear} decisions certified a corridor that lay inside the barrier volume, the first 1.3\\,s before contact, "
    "because carving had labelled those cells free. Two steps were refused and both released on re-observation. Contact "
    "is a slide, not an impact: the body is held at 0.2500\\,m, its own radius, while the arm drags 5.51\\,m along the "
    "face, median 3.7\\,N over the 200 stored force records, one 46.7\\,N transient. Where the sensor returns nothing, "
    "the map fills the void with free labels, and a gate that trusts labels has nothing to refuse."
)

OLD_TAIL = ("Frequency is not the medicine: checking more often against a map that cannot answer is what exhausted "
            "the streak; with a fallback that keeps the checker, the per-tick gate would have been alive at the arm, "
            "and the paragraph below flies that case.")

NEW_TAIL = ("Frequency is not the medicine: checking a map that cannot answer exhausted the streak; keeping the "
            "checker would have left the per-tick gate alive at the arm, which the paragraph below flies.")

OLD_AUDIT = "five are log queries, the sixth needs an oracle (Prop.~1)"
NEW_AUDIT = "four are log queries; map truth needs an oracle and dynamics a model (Prop.~1)"

OLD_LIM2 = ("\\item \\textbf{Glancing contact, no \\textsc{clear} inside the corridor.} The vehicle is never stopped, "
            "so whether a detected contact would prevent the mission is untested; the positive verdict fires only "
            "off-route, on 38 decisions, all correct at 2.26--4.65\\,m.")
NEW_LIM2 = ("\\item \\textbf{Recorded contact, never consumed.} The force channel is logged but no controller logic "
            "reads it, so whether a detected contact would prevent the mission is untested; the positive verdict "
            "fires only off-route, on 38 decisions, all correct at 2.26--4.65\\,m.")

with io.open(TEX, 'r', encoding='utf-8', newline='') as fh:
    text = fh.read()
assert text.count(OLD_PARA) == 1, 'paragraph anchor not unique'
assert text.count(OLD_TAIL) == 1, 'tail anchor not unique'
assert text.count(OLD_AUDIT) == 1, 'audit anchor not unique'
assert text.count(OLD_LIM2) == 1, 'limitation anchor not unique'

text = text.replace(OLD_PARA, NEW_PARA).replace(OLD_TAIL, NEW_TAIL)
text = text.replace(OLD_AUDIT, NEW_AUDIT).replace(OLD_LIM2, NEW_LIM2)

shutil.copy2(TEX, BAK)
with io.open(TEX, 'w', encoding='utf-8', newline='') as fh:
    fh.write(text)
print('old words:', len(OLD_PARA.split()), 'new words:', len(NEW_PARA.split()))
print('bytes now:', TEX.stat().st_size, 'backup:', BAK.name)
print('bare LF count:', text.count('\n') - text.count('\r\n'))
