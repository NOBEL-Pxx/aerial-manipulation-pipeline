# -*- coding: utf-8 -*-
"""Round 13 (v14c): fold the bounded-wait paragraph into the limitations and tighten
three paragraphs to recover the eight lines the new evidence costs."""
import io
from pathlib import Path

TEX = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.tex')

PROSE_NARROW = (
    "Two narrowings follow. A certificate never revisited is not the hazard here: the leg boundary "
    "re-certifies and still met an obstacle appearing 12\\,m out---the least frequent checker produced the only "
    "safe pass. The hazard is self-removal: the cone that fired in the safe case lives inside the gate, so "
    "disabling it disables the only channel still looking, and the per-tick cells removed it before there was "
    "anything to see. Frequency is not the medicine: keeping the checker would have left the per-tick gate "
    "alive at the arm."
)

PROSE_GUARD = (
    "Keeping the checker is the branch the grid does not fly, so it was flown separately under a two-tier rule "
    "applied at each 0.4\\,s step: the sampled corridor of the body centre ahead (0.88\\,m at 0.5\\,m/s, "
    "1.33\\,m at 1\\,m/s) must be known-free, and no cell within a $\\pm0.55$\\,m ring may be occupied. Unknown "
    "cells in that ring are logged \\emph{unverified} and do not veto---376 of 448 \\textsc{clear} decisions "
    "carried them, mean 2.7---so the rule certifies the centre path, not the swept body: Def.~1 containment is "
    "met on the corridor, not the ring. A refusal holds the step, re-observes from four yaw offsets, and ends "
    "the run after 3\\,s. The visible box stops at 0.877\\,m centre clearance---0.627\\,m of gap against "
    "0.273\\,m of braking need at 0.485\\,m/s---24.599\\,m flown, no contact, the last eight of 130 queries "
    "refused on occupied cells. The invisible box costs 77.6\\,m and 1{,}596 contact frames: the deltas replay "
    "over 450 queries, 66 corridors reach the barrier, 64 released \\textsc{clear}---13 before the first contact, "
    "earliest 5.2\\,s ahead, last 0.35\\,s, 51 while sliding---on cells carving had labelled free. Contact is a "
    "slide: 26.6\\,s along the face, 5.51\\,m at 0.2500\\,m centre clearance, median 3.7\\,N over 200 stored force "
    "records. Withdrawing those labels and holding all else fixed turns all 64 to \\textsc{undecidable}; the "
    "same run halts with no contact frame and 0.30\\,m of centre clearance, 4.9\\,cm of skin, left. Where the "
    "sensor returns nothing the map fills the void with free labels, and a gate that trusts labels has nothing "
    "to refuse."
)

DELETED_WAIT = (
    "Bounded wait buys no availability either: three holds at coverage 0.372, 0.346, 0.333, a fourth decision "
    "exhausted, and a fail-closed halt 0.383\\,m \\emph{nearer} the box than the plain stop. Waiting cannot "
    "manufacture evidence a sensor does not receive."
)

PAIRS = [
    # 1. narrowings
    ("Two narrowings follow. A certificate never revisited is not, here, the hazard: the leg boundary "
     "re-certifies and still saw an obstacle appear 12\\,m out---the least frequent checker produced the only "
     "safe pass. The hazard is self-removal: the cone that fired in the safe case lives inside the gate, so "
     "disabling the gate disables the only channel still looking, and the per-tick cells removed it before there "
     "was anything to see. Frequency is not the medicine: checking a map that cannot answer exhausted the streak; "
     "keeping the checker would have left the per-tick gate alive at the arm.", PROSE_NARROW),
    # 2. guarded paragraph (current text after previous edits)
    ("Keeping the checker is the branch the grid does not fly, so it was flown separately under a two-tier rule "
     "applied at each 0.4\\,s step: the sampled corridor of the body centre ahead (0.88\\,m at 0.5\\,m/s, "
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
     "26.6\\,s of travel along the face, 5.51\\,m, the root held at 0.2500\\,m---its own radius---median "
     "3.7\\,N over the 200 stored force records. Withdrawing those free labels and holding everything else fixed "
     "turns all 64 to \\textsc{undecidable}, and the same run then halts with 1{,}596 contact frames becoming "
     "zero and 0.30\\,m of centre clearance left: the misinformation, not the rule, was load-bearing. Where the "
     "sensor returns nothing the map fills the void with free labels, and a gate that trusts labels has nothing "
     "to refuse.", PROSE_GUARD),
    # 3. drop the bounded-wait paragraph
    (DELETED_WAIT, ""),
    # 4. fold its message into limitation 5
    ("\\item \\textbf{Wait and braking.} Bounded wait ends 0.383\\,m nearer the box than the plain stop; "
     "$vT+v^2/2a\\approx0.81$--$1.41$\\,m fits inside 24.9\\,m---feasible, not invariant "
     "(Sec.~\\ref{sec:validity}).",
     "\\item \\textbf{Wait and braking.} Bounded wait, three holds at coverage 0.372, 0.346, 0.333, ends 0.383\\,m "
     "nearer the box than the plain stop: waiting cannot manufacture evidence. $vT+v^2/2a\\approx0.81$--"
     "$1.41$\\,m fits inside 24.9\\,m---feasible, not invariant (Sec.~\\ref{sec:validity})."),
    # 5. input-domain tail
    ("both come from one source, so a crane entering after a map is cut is unobserved by either until sensed.",
     "both come from one source, so a crane entering after a map is cut is unseen by both."),
    # 6. principle 1 tail
    ("Two criteria on one memory are one measurement reported twice: a separate implementation catches a bad "
     "plan, only a differently-sourced observation a bad map.",
     "Two criteria on one memory are one measurement reported twice: a separate implementation catches a bad "
     "plan, a differently-sourced observation a bad map."),
]

with io.open(TEX, 'r', encoding='utf-8', newline='') as fh:
    text = fh.read()
for i, (old, new) in enumerate(PAIRS):
    assert text.count(old) == 1, 'anchor %d count %d' % (i, text.count(old))
    text = text.replace(old, new)
with io.open(TEX, 'w', encoding='utf-8', newline='') as fh:
    fh.write(text)
print('bytes:', TEX.stat().st_size, 'bare LF:', text.count('\n') - text.count('\r\n'))
