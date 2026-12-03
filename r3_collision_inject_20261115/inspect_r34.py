"""Verify the round-34 PDF against the claims changed in the manuscript.

Checks page count, the renamed stop-acceptance test, the exact-gate stop audit,
the repeat-scan result, the takeoff scope statement, and the absence of the
superseded "certified stop" wording.  Renders every page for layout inspection.
"""
from pathlib import Path
import hashlib
import json
import re

import pymupdf

PAPER = Path(__file__).resolve().parent
PDF = PAPER / 'main.pdf'
OUT = PAPER / '_verify_r34'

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
    'term_acceptance': 'physical stop acceptance test' in flat,
    'definition_renamed': 'Definition 2 (fixed-window physical stop acceptance test' in flat,
    'certified_stop_contract': 'CertifiedStop' in flat,
    'stop_test_not_certified': 'passes Definition 2 but is not a CertifiedStop' in flat,
    'exact_stop_900': 'all 900 intervals outside known-free coverage' in flat,
    'exact_stop_seven': 'seven unlabelled cubes at' in flat,
    'exact_stop_fourteen': 'fourteen at 0.641' in flat,
    'exact_stop_68_437': '68.437' in flat,
    'tail_282_6': '282.6' in flat,
    'tail_67_4': '67.4' in flat,
    'tail_repeat_0_59': '0.59' in flat,
    'tail_repeat_2_25': '2.25' in flat,
    'tail_not_reproduce': 'did not reproduce' in flat,
    'wcet_not_bound': 'does not bound' in flat,
    'takeoff_climb_6_643': '6.643' in flat,
    'scope_mission_legs': 'SafetyScope' in flat,
    'no_independent_guard': 'no independent takeoff guard is claimed' in flat,
    'cold_start_unproven': 'is unproven' in flat,
    'zero_utility': 'zero horizontal task progress' in flat,
    'failure_analysis_not_method': 'not a demonstrated runtime assurance method' in flat,
    'no_old_certified_stop': '15 s certified stop' not in flat,
    'no_seven_certified': 'seven certified' not in flat,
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
