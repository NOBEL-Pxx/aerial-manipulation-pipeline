# -*- coding: utf-8 -*-
"""Round 14 (v15): publish the oracle filter semantics and stop dynamics, name the
0.75 m/0.2 m sampling, and move the headline result into the abstract."""
import io
from pathlib import Path

TEX = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.tex')

PAIRS = [
    # sampling geometry
    ("the sampled corridor of the body centre ahead (0.88\\,m at 0.5\\,m/s, 1.33\\,m at 1\\,m/s) must be known-free",
     "the corridor of the body centre ahead, sampled every 0.2\\,m on the 0.75\\,m lattice (0.88\\,m at 0.5\\,m/s, "
     "1.33\\,m at 1\\,m/s), must be known-free"),
    # oracle filter semantics + stop dynamics
    ("Withdrawing those labels (an oracle intervention, not a policy) turns all 64 to \\textsc{undecidable} on "
     "replay, and re-flown with everything else fixed the same rule halts without one contact frame, 0.30\\,m of "
     "centre clearance and 4.9\\,cm of skin left.",
     "Withdrawing those labels (an oracle intervention, not a policy) turns all 64 to \\textsc{undecidable} on "
     "replay; the filter acts on the free set the gate reads at every query, not once, because carving refills "
     "the box---5 of the 85 deltas that write free cells there land after the first refusal. Re-flown with "
     "everything else fixed the same rule stops: the refusal brakes 0.46 to 0.18\\,m/s in 0.5\\,s, then creeps at "
     "0.22\\,m/s, so the 3\\,s timer, not a braking model, sets the margin---0.30\\,m of centre clearance, "
     "4.9\\,cm of skin, no contact frame."),
    # contact sentence
    ("Contact is a slide: 26.6\\,s, 5.51\\,m along the face at 0.2500\\,m centre clearance, median 3.7\\,N over "
     "the 200 stored force records, one 46.7\\,N peak.",
     "Contact is a slide: 26.6\\,s, 5.51\\,m along the face, median 3.7\\,N, peak 46.7\\,N over 200 stored force "
     "records."),
    # diagnosis sentence
    ("The diagnosis reduces to six quantities (Table~\\ref{tab:audit}): four are log queries; map truth needs an "
     "oracle and dynamics a model (Prop.~1). None suffices and none alone convicts: each is a contract "
     "violation, the direction a diagnostic needs.",
     "Six quantities (Table~\\ref{tab:audit}): four come from the log; map truth needs an oracle and dynamics a "
     "model (Prop.~1). None suffices, and each is a contract violation, the direction a diagnostic needs."),
    # cone sentence
    ("The cone counts occupied cells only: at that query 48 cells lay inside its band, all of them the box's, and "
     "deleting those 48 empties the band, so the verdict the box produced reads \\textsc{clear} without it.",
     "The cone counts occupied cells only: 48 cells lay in its band, all the box's; deleting them empties the "
     "band, so the box's verdict reads \\textsc{clear} without it."),
    # theorem disclaimer
    ("It is kept for what it proves; the operational statement is the contract of Sec.~\\ref{sec:grid}, and we no "
     "longer offer the theorem as the paper's central formal claim.",
     "It is kept for what it proves; the operational statement is the contract of Sec.~\\ref{sec:grid}."),
    # abstract: drop the vacuity aside, add the guarded headline
    ("Nor is vacuity the interesting case---on an empty map the criterion returns \\textsc{undecidable}, not "
     "\\textsc{clear}; silence is not a safety claim.",
     "On an empty map the criterion returns \\textsc{undecidable}, not \\textsc{clear}: silence is not a safety "
     "claim."),
    ("What survives is narrower than the sample:",
     "Keeping the checker instead certifies a 0.88\\,m corridor, not the body, yet the cause is the evidence: all "
     "64 of its dangerous \\textsc{clear}s rest on cells carved free inside the box, and withdrawing those labels "
     "turns every one of them \\textsc{undecidable} and the run into a stop without contact. What survives is "
     "narrower than the sample:"),
]

with io.open(TEX, 'r', encoding='utf-8', newline='') as fh:
    text = fh.read()
for i, (old, new) in enumerate(PAIRS):
    assert text.count(old) == 1, 'anchor %d count %d' % (i, text.count(old))
    text = text.replace(old, new)
with io.open(TEX, 'w', encoding='utf-8', newline='') as fh:
    fh.write(text)
print('bytes:', TEX.stat().st_size)
