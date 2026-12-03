import pymupdf
d = pymupdf.open('main.pdf')
for i in (11, 12):
    d[i].get_pixmap(dpi=110).save(f'_w{i+1}.png')
print('ok')
