"""Verify the round-33 PDF against the numbers quoted in the manuscript.

The check is deliberately narrow: page count, text-level presence of the
corrected volume counts, the in-loop timing split, the handover rates, and the
absence of superseded claims.  It also renders every page so the two-column
layout can be inspected without rebuilding.
"""
from pathlib import Path
import hashlib
import json
import re

import pymupdf

PAPER = Path(__file__).resolve().parent
PDF = PAPER / 'main.pdf'
OUT = PAPER / '_verify_r33'

doc = pymupdf.open(PDF)
text = '\n'.join(p.get_text() for p in doc)
flat = re.sub(r'\s+', ' ', text)
first = doc[0].get_text()
abstract = first.split('Abstract—', 1)[1].split('I. INTRODUCTION', 1)[0]

word_re = re.compile(r"[A-Za-z0-9][A-Za-z0-9'’\-\.]*")
words = len(word_re.findall(flat))
abstract_words = len(word_re.findall(abstract))

checks = {
    'pages_24': doc.page_count == 24,
    'frames_3595': '3,595' in flat,
    'frames_27411': '27,411' in flat,
    'segments_3642': '3,642' in flat,
    'segments_27410': '27,410' in flat,
    'queries_532': '532' in flat,
    'queries_954': '954' in flat,
    'stop_5197': '5,197' in flat,
    'stop_27478': '27,478' in flat,
    'stop_1602': '1,602' in flat,
    'handover_11_62': '11.62' in flat,
    'handover_89_40': '89.40' in flat,
    'exact_query_0339': '0.339' in flat,
    'sensing_166_0': '166.0' in flat,
    'decision_168_6': '168.6' in flat,
    'no_stale_163_1': '163.1' not in flat,
    'no_old_1070_claim': 'Rather than 1,070' not in flat,
    'negative_utility': 'zero horizontal task progress' in flat,
    'failure_analysis_not_method': 'not a demonstrated runtime assurance method' in flat,
}

out = dict(
    pdf=str(PDF),
    pages=doc.page_count,
    bytes=PDF.stat().st_size,
    sha256=hashlib.sha256(PDF.read_bytes()).hexdigest(),
    words=words,
    abstract_words=abstract_words,
    checks=checks,
    all_checks_pass=all(checks.values()),
)

OUT.mkdir(exist_ok=True)
(OUT / 'verification.json').write_text(json.dumps(out, indent=1), encoding='utf-8')
for i, page in enumerate(doc, 1):
    pix = page.get_pixmap(dpi=110)
    pix.save(OUT / f'page_{i:02d}.png')

if not out['all_checks_pass']:
    raise SystemExit(json.dumps(out, indent=2))
print(json.dumps(out, indent=2))
