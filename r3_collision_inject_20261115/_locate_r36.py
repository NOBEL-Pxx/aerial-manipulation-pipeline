import pymupdf
d = pymupdf.open('main.pdf')
for i, p in enumerate(d):
    t = p.get_text()
    hits = [k for k in ['The exact predicate in the loop', 'The gate decomposed', 'A 2x2 separates', 'The predicted and executed sweeps'] if k in t]
    if hits:
        print(i + 1, hits)
