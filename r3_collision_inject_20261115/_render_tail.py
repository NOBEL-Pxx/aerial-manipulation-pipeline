import pymupdf
d = pymupdf.open('main.pdf')
for i in (12, 13, 14):
    pix = d[i].get_pixmap(dpi=110)
    pix.save(f'_v{i+1}.png')
print('ok')
