import pymupdf
d = pymupdf.open('main.pdf')
for i, p in enumerate(d):
    t = p.get_text()
    flags = ['943', '4/4', '30,636', '3,595', '27,411', '73.7', 'centre-lattice']
    hits = [f'{k}={t.count(k)}' for k in flags if t.count(k)]
    print(i + 1, '; '.join(hits))
