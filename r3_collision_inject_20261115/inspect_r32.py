import json, re
from pathlib import Path
import pymupdf

PDF = Path('main.pdf')
doc = pymupdf.open(PDF)
text = '\n'.join(p.get_text() for p in doc)
flat = re.sub(r'\s+', ' ', text)
blocks = doc[0].get_text('blocks')
abstract = ' '.join(b[4] for b in blocks[2:6])
abstract = abstract.replace('Abstract—', ' ')
abstract = re.sub(r'\s+', ' ', abstract).strip()
words = re.findall(r"[A-Za-z0-9][A-Za-z0-9'’\-\.]*", flat)
abstract_words = len(re.findall(r"[A-Za-z0-9][A-Za-z0-9'’\-\.]*", abstract))
checks = {
    'frames_3595': '3,595' in flat or '3595' in flat,
    'frames_27411': '27,411' in flat or '27411' in flat,
    'segments_3642': '3,642' in flat or '3642' in flat,
    'segments_27410': '27,410' in flat or '27410' in flat,
    'queries_532': '532' in flat,
    'queries_954': '954' in flat,
    'no_endpoint_witness': 'endpoint' in flat.lower() and 'contained' in flat.lower(),
    'one_point_four': '1.4' in flat,
    'stop_5197': '5,197' in flat or '5197' in flat,
    'stop_27478': '27,478' in flat or '27478' in flat,
    'stop_1602': '1,602' in flat or '1602' in flat,
    'stop_67': '67' in flat,
    'geometry_conformance': 'conformance' in flat.lower(),
    'no_old_1070_claim': 'Rather than 1,070' not in flat,
}
out = dict(pages=doc.page_count, bytes=PDF.stat().st_size, words=len(words),
           abstract_words=abstract_words, checks=checks)
Path('_verify_r32').mkdir(exist_ok=True)
Path('_verify_r32/verification.json').write_text(json.dumps(out, indent=1), encoding='utf-8')
print(json.dumps(out, indent=2))
