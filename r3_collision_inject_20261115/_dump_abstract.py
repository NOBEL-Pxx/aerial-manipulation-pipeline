import pymupdf
d = pymupdf.open('main.pdf')
bs = [b for b in d[0].get_text('blocks', sort=True) if 140 <= b[1] < 345 and b[0] < 570]
for b in bs:
    print('---BLOCK y=', round(b[1]), 'x=', round(b[0]), '---')
    print(b[4])
