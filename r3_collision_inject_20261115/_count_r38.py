import pymupdf, re, sys

d = pymupdf.open(sys.argv[1])
pages = [p.get_text() for p in d]
text = '\n'.join(pages)
flat = re.sub(r'\s+', ' ', text)
abstract = pages[0].split('Abstract—', 1)[1].split('I. INTRODUCTION', 1)[0]
word_re = re.compile(r"[A-Za-z0-9][A-Za-z0-9'’\-\.]*")
print('pages', d.page_count)
print('abstract_words', len(word_re.findall(abstract)))
print('words', len(word_re.findall(flat)))
