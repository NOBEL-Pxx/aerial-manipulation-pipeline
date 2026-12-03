# -*- coding: utf-8 -*-
"""Round 13 (v14h): make limitation 4 name the guarded corridor as the isolating object."""
import io
from pathlib import Path

TEX = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.tex')

OLD = ("The guarded corridors are that object at 0.88\\,m, not at 3\\,m, and "
       "they certify the centre path only.")
NEW = ("The guarded corridors at 0.88\\,m are that isolating object, not the 3\\,m tube, and they certify "
       "the centre path only.")

with io.open(TEX, 'r', encoding='utf-8', newline='') as fh:
    text = fh.read()
assert text.count(OLD) == 1, text.count(OLD)
text = text.replace(OLD, NEW)
with io.open(TEX, 'w', encoding='utf-8', newline='') as fh:
    fh.write(text)
print('bytes:', TEX.stat().st_size)
