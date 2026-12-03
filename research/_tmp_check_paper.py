import pymupdf

PDF = r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.pdf'
doc = pymupdf.open(PDF)
print('pages:', doc.page_count)
for i, page in enumerate(doc, 1):
    t = page.get_text('text', sort=True)
    tag = ''
    if 'two-tier rule' in t:
        tag += ' [v2 para]'
    if 'Two narrowings follow' in t:
        tag += ' [narrowings]'
    if 'Limitations and Threats' in t:
        tag += ' [limitations]'
    if 'REFERENCES' in t:
        tag += ' [refs]'
    print('page', i, 'chars', len(t), tag)
