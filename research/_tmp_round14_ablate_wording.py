# -*- coding: utf-8 -*-
"""Round 13 (v14d): make the ablation sentence distinguish the replay flip from the
re-flown run, and mark the intervention as an oracle."""
import io
from pathlib import Path

TEX = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.tex')

OLD = ("Withdrawing those labels and holding all else fixed turns all 64 to \\textsc{undecidable}; the "
       "same run halts with no contact frame and 0.30\\,m of centre clearance, 4.9\\,cm of skin, left.")
NEW = ("Withdrawing those labels (an oracle intervention, not a policy) turns all 64 to \\textsc{undecidable} "
       "on replay, and re-flown with everything else fixed the same rule halts without one contact frame, "
       "0.30\\,m of centre clearance and 4.9\\,cm of skin left.")

with io.open(TEX, 'r', encoding='utf-8', newline='') as fh:
    text = fh.read()
assert text.count(OLD) == 1, text.count(OLD)
text = text.replace(OLD, NEW)
with io.open(TEX, 'w', encoding='utf-8', newline='') as fh:
    fh.write(text)
print('bytes:', TEX.stat().st_size)
