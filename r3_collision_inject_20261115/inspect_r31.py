"""Verify the round-31 PDF against the claims the volume audit supports."""
import json
import re
from pathlib import Path

import pymupdf

ROOT = Path(__file__).resolve().parent
PDF = ROOT / 'main.pdf'
OUT = ROOT / '_verify_r31'
OUT.mkdir(exist_ok=True)


def norm(s):
    return re.sub(r'\s+', ' ', s.replace('-\n', '')).lower()


def words(s):
    return len(re.findall(r"[A-Za-z0-9][A-Za-z0-9'./+-]*", s))


with pymupdf.open(PDF) as doc:
    pages = doc.page_count
    page_text = [p.get_text() for p in doc]
    text = '\n\n'.join(page_text)
    raw = ' '.join(norm(p) for p in page_text)
    total_words = words(text)
    p1_blocks = doc[0].get_text('blocks', sort=True)
    abstract = ' '.join(
        b[4] for b in p1_blocks
        if ((b[0] < 305 and 138 <= b[1] < 495) or (b[0] >= 305 and 138 <= b[1] < 343)))
    abstract_words = words(abstract)

    needles = {
        'cube_not_centre': 'a cell label is a cube, not a centre',
        'frame_counts': '3,595 of 30,636',
        'cube_208': '27,411',
        'fallback_volume': 'the exact cube audit gives 3/4 online',
        'fixture_volume': 'of the four pre-contact fixtures, two pass',
        'hold_match': '4.1 mm/s',
        'handover_73_7': '73.7 mm',
        'audit_principle': 'audit the audit geometry before trusting its failures',
        'stop_withdrawn': 'no stop count is tabulated',
        'strict_bootstrap': 'all 28 queries are',
    }
    key_pages = {}
    for name, needle in needles.items():
        key_pages[name] = [i + 1 for i, t in enumerate(page_text) if norm(needle) in norm(t)]

    stale = [
        'executed body containment passes in 4/4',
        'holds everywhere at \\epsilon = 0 and fails on 943',
        'the body lies inside its certificate on all 30,636',
        'never fails to cover the body',
        'no frame in which the body itself leaves',
        '4/4 executed containment failures',
    ]
    stale_norm = [norm(s) for s in stale]

    abstract_claims = ['3,595', '27,411', '73.7', '3/4', '2/4', '21.2', '4.1', '23']
    checks = {
        'pages_24_or_less': pages <= 24,
        'abstract_under_600_words': abstract_words < 600,
        'abstract_has_volume_counts': all(c in abstract for c in abstract_claims),
        'cube_rule_defined': bool(key_pages['cube_not_centre']),
        'frame_volume_counts': any(p > 1 for p in key_pages['frame_counts']) and any(p > 1 for p in key_pages['cube_208']),
        'fallback_volume_counts': any(p > 1 for p in key_pages['fallback_volume']) and any(p > 1 for p in key_pages['fixture_volume']),
        'hold_matched_baseline': any(p > 1 for p in key_pages['hold_match']),
        'handover_volume': any(p > 1 for p in key_pages['handover_73_7']),
        'audit_principle': bool(key_pages['audit_principle']),
        'stop_count_withdrawn': any(p > 1 for p in key_pages['stop_withdrawn']),
        'strict_bootstrap': any(p > 1 for p in key_pages['strict_bootstrap']),
        'stale_phrases_absent': all(s not in raw for s in stale_norm),
    }

    for i, page in enumerate(doc, 1):
        page.get_pixmap(matrix=pymupdf.Matrix(1.6, 1.6), alpha=False).save(
            OUT / f'page_{i:02d}.png')

report = dict(
    pages=pages,
    bytes=PDF.stat().st_size,
    words=total_words,
    abstract_words=abstract_words,
    key_pages=key_pages,
    checks=checks,
    all_checks_pass=all(checks.values()),
)
(OUT / 'verification.json').write_text(json.dumps(report, indent=1), encoding='utf-8')
print(json.dumps(report, indent=1))
