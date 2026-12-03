import pymupdf, sys
from pathlib import Path
d = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115')
doc = pymupdf.open(d / 'main.pdf')
print('pages', len(doc))
for i in range(len(doc)):
    p = doc[i]
    txt = p.get_text()
    if 'fig9' in txt or 'stopevents' in txt:
        pass
    imgs = p.get_images(full=True)
    if imgs:
        print('page', i + 1, 'images', len(imgs))
for i in (9, 10, 11, 12, 13):
    if i <= len(doc):
        pix = doc[i - 1].get_pixmap(dpi=130)
        pix.save(d / 'png' / f'p{i}.png') if (d / 'png').exists() else pix.save(d / f'_p{i}.png')
print('done')
