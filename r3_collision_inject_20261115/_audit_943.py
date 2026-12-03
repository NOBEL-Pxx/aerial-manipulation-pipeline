import pymupdf
d = pymupdf.open('main.pdf')
for pno in [12, 13, 17]:
    t = d[pno].get_text().replace('\n', ' ')
    for pos in [i for i in range(len(t)) if t.startswith('943', i)]:
        print('PAGE', pno + 1, '...', t[max(0, pos - 260):pos + 220], '...')
        print()
