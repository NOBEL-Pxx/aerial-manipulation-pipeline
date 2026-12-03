import pymupdf
d = pymupdf.open('main.pdf')
for i, p in enumerate(d):
    t = p.get_text()
    print(f'--- page {i+1}: {len(t)} chars, first line: {t.strip().splitlines()[0][:80] if t.strip() else "(empty)"}')
