import json, re
from pathlib import Path
import pymupdf

ROOT = Path(__file__).resolve().parent
PDF = ROOT / 'main.pdf'
OUT = ROOT / '_verify_r30'
OUT.mkdir(exist_ok=True)
norm = lambda s: re.sub(r'\s+', ' ', s.replace('-\n', '')).lower()

with pymupdf.open(PDF) as doc:
    pages = doc.page_count
    page_text = [p.get_text('text', sort=True) for p in doc]
    block_text = [' '.join(b[4] for b in p.get_text('blocks', sort=True)) for p in doc]
    text = '\n\n'.join(page_text)
    words = len(re.findall(r"[A-Za-z0-9][A-Za-z0-9'./+-]*", text))
    blocks = doc[0].get_text('blocks', sort=True)
    abstract = ' '.join(b[4] for b in blocks if b[0] < 310 and 135 < b[1] < 455)
    abs_words = len(re.findall(r"[A-Za-z0-9][A-Za-z0-9'./+-]*", abstract))
    key_pages = {}
    needles = {
        'corrected_audit': 'executed body containment passes in 4/4',
        'sweep': 'all 28 queries are',
        'hold': 'all 450 steps slow the body',
        'withdrawal': 'no such count is certified',
        'stop_withdrawn': 'No stop count is tabulated',
    }
    for name, needle in needles.items():
        key_pages[name] = next((i + 1 for i, t in enumerate(block_text) if norm(needle) in norm(t)), None)
    stale = [
        'none of the four contact-free',
        'every one of the four stopped',
        '0/4 is an executed CertifiedStop',
        'physical stopping and certified stopping remain different',
        'All 899 post-refusal intervals in every run',
    ]
    checks = {
        'pages_23_or_less': pages <= 23,
        'abstract_under_400_words': abs_words < 400,
        'corrected_audit': key_pages['corrected_audit'] is not None,
        'bootstrap_sweep': key_pages['sweep'] is not None,
        'hold_response': key_pages['hold'] is not None,
        'stop_count_withdrawn': key_pages['withdrawal'] is not None and key_pages['stop_withdrawn'] is not None,
        'stale_phrases_absent': all(norm(s) not in norm(text) for s in stale),
    }
    for i, page in enumerate(doc, 1):
        page.get_pixmap(matrix=pymupdf.Matrix(1.6, 1.6), alpha=False).save(OUT / f'page_{i:02d}.png')
    report = dict(pages=pages, bytes=PDF.stat().st_size, words=words,
                  abstract_words=abs_words, key_pages=key_pages, checks=checks,
                  all_checks_pass=all(checks.values()))
(OUT / 'verification.json').write_text(json.dumps(report, indent=1), encoding='utf-8')
print(json.dumps(report, indent=1))
