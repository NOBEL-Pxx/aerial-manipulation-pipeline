import pymupdf
d = pymupdf.open('main.pdf')
for i, p in enumerate(d):
    t = p.get_text()
    for k in ['954 inflated', 'The 954 inflated', 'could be resolved']:
        if k in t:
            print(i + 1, k)
