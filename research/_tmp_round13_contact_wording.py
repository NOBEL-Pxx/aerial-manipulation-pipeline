# -*- coding: utf-8 -*-
"""Round 13f: attribute the sustained contact to geometry rather than to a link."""
import io
from pathlib import Path

TEX = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.tex')

OLD = ("Contact is a slide: the body is held at 0.2500\\,m, its own radius, while the arm drags 5.51\\,m "
       "along the face at a median 3.7\\,N over the 200 stored force records, one 46.7\\,N transient.")
NEW = ("Contact is a slide, not an impact: the root holds 0.2500\\,m from the face, its own radius, for 26.6\\,s "
       "and 5.51\\,m of travel, at a median 3.7\\,N over the 200 stored force records, one 46.7\\,N transient.")

with io.open(TEX, 'r', encoding='utf-8', newline='') as fh:
    text = fh.read()
assert text.count(OLD) == 1
text = text.replace(OLD, NEW)
with io.open(TEX, 'w', encoding='utf-8', newline='') as fh:
    fh.write(text)
print('bytes:', TEX.stat().st_size, 'bare LF:', text.count('\n') - text.count('\r\n'))
