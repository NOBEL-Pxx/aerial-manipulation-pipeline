# -*- coding: utf-8 -*-
"""Round 13b: compress the revised paragraph and neighbouring text back to
8 body pages without dropping any of the new evidence."""
import io
from pathlib import Path

TEX = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.tex')

OLD = (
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

NEW = (
    "Keeping the checker is the branch the grid does not fly, so it was flown separately under a two-tier rule applied "
    "to each 0.4\\,s step: release only if the 0.88\\,m corridor ahead is known-free and no cell in the $\\pm0.55$\\,m "
    "envelope is occupied; a refusal holds the step, re-observes from four yaw offsets, and ends the run after 3\\,s "
    "without a release. The visible box stops at 0.877\\,m centre clearance---0.627\\,m of gap against 0.273\\,m of "
    "braking need at 0.485\\,m/s---24.599\\,m flown, no contact, the eight refused steps reading cells the box had "
    "marked occupied. The invisible box costs 77.6\\,m and 1{,}596 contact frames, now per decision: replaying the map "
    "deltas reproduces all 452, and 64 \\textsc{clear} decisions certified a corridor lying inside the barrier, the "
    "first 1.3\\,s before contact, on cells carving had labelled free; two steps were refused and both released on "
    "re-observation. Contact is a slide: the body is held at 0.2500\\,m, its own radius, while the arm drags 5.51\\,m "
    "along the face at a median 3.7\\,N, one 46.7\\,N transient. Where the sensor returns nothing, the map fills the "
    "void with free labels, and a gate that trusts labels has nothing to refuse."
)

OLD_BW = ("Bounded wait, re-flown with the barrier, buys no availability either: three holds at coverage 0.372, 0.346, "
          "0.333 with the anchor creeping 0.13\\,m forward per cycle, a fourth decision exhausted, and a fail-closed "
          "halt 0.383\\,m \\emph{nearer} the box than the plain stop (24.532\\,m against 24.915\\,m), three seconds later.")
NEW_BW = ("Bounded wait, re-flown with the barrier, buys no availability either: three holds at coverage 0.372, 0.346, "
          "0.333 with the anchor creeping 0.13\\,m per cycle, a fourth decision exhausted, and a fail-closed halt "
          "0.383\\,m \\emph{nearer} the box than the plain stop, three seconds later.")

OLD_L1 = ("\\item \\textbf{Six corridors, one box.} The placement sweep reproduces the same gap and contact count but "
          "for one 4\\,m side-shift (0.309\\,m, diagonal): invariance holds for where the box sits, not whether it blocks.")
NEW_L1 = ("\\item \\textbf{Six corridors, one box.} The placement sweep reproduces the gap but for one 4\\,m side-shift "
          "(0.309\\,m, diagonal): invariance holds for where the box sits, not whether it blocks.")

OLD_L4 = ("\\item \\textbf{The isolating certificate is not constructible here.} A tube both fully covered and wholly "
          "false-free would separate correctness from coverage, and none exists: of 3{,}426 poses the 79 whose tube "
          "held the box kept 29--39 unknown cells (best 0.628).")
NEW_L4 = ("\\item \\textbf{The isolating certificate is not constructible here.} No tube is both fully covered and "
          "wholly false-free: of 3{,}426 poses the 79 whose tube held the box kept 29--39 unknown cells (best 0.628).")

OLD_EXT = ("\\emph{Internal}: input domains, not a renderer, on a deterministic sample. \\emph{External}: one scene, "
           "one box, one gate audited, contact as a proxy.")
NEW_EXT = ("\\emph{Internal}: one deterministic sample, input domains not a renderer. \\emph{External}: one scene, one "
           "box, one gate, contact as a proxy.")

with io.open(TEX, 'r', encoding='utf-8', newline='') as fh:
    text = fh.read()
for old, new, tag in ((OLD, NEW, 'para'), (OLD_BW, NEW_BW, 'bounded-wait'), (OLD_L1, NEW_L1, 'lim1'),
                      (OLD_L4, NEW_L4, 'lim4'), (OLD_EXT, NEW_EXT, 'ext')):
    assert text.count(old) == 1, 'anchor not unique: ' + tag
    text = text.replace(old, new)
with io.open(TEX, 'w', encoding='utf-8', newline='') as fh:
    fh.write(text)
print('paragraph words:', len(NEW.split()))
print('bytes:', TEX.stat().st_size)
print('bare LF count:', text.count('\n') - text.count('\r\n'))
