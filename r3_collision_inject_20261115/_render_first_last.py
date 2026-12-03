import pymupdf
from pathlib import Path
d = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115')
doc = pymupdf.open(d / 'main.pdf')
print('pages', len(doc))
for i in (0, len(doc) - 1):
    doc[i].get_pixmap(dpi=120).save(d / f'_q{i + 1}.png')
print('ok')
