"""Read back and render the revised paper for delivery verification."""
import json
import re
from pathlib import Path

import pymupdf
from PIL import Image, ImageDraw

ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115')
OUT = ROOT / '_verify_r28'
OUT.mkdir(exist_ok=True)
PDF = ROOT / 'main.pdf'

with pymupdf.open(PDF) as doc:
    pages = [p.get_text('text', sort=True) for p in doc]
    text = '\n'.join(pages)
    required = [
        'Corrected closed-loop flights', '21,195', '4.1527', '0.6251',
        '649.5', '82.3–85.5', '0.1926', '324 unknown cells',
        '200 contact events', '6,000 queries',
    ]
    forbidden = ['predictive form of the clause is defined here and not executed',
                 'No run here issues a prospective refusal',
                 'Both repairs were measured beside the loop']
    normalized = re.sub(r'\s+', ' ', text)
    missing = [s for s in required if s.lower() not in normalized.lower()]
    stale = [s for s in forbidden if s.lower() in normalized.lower()]
    table_pages = [i + 1 for i, t in enumerate(pages) if 'corrected closed-loop flights' in t.lower()]
    rendered = []
    for i, page in enumerate(doc):
        scale = 2.0 if i + 1 in table_pages or i in (0, doc.page_count - 1) else 0.85
        pix = page.get_pixmap(matrix=pymupdf.Matrix(scale, scale), alpha=False)
        target = OUT / f'page_{i+1:02d}.png'
        pix.save(target)
        rendered.append(target)
    # Contact sheets, six pages per sheet, for whole-document visual inspection.
    sheets = []
    for start in range(0, len(rendered), 6):
        thumbs = []
        for path in rendered[start:start + 6]:
            image = Image.open(path).convert('RGB')
            image.thumbnail((510, 660))
            thumbs.append((path, image.copy()))
        sheet = Image.new('RGB', (3 * 530, 2 * 700), 'white')
        draw = ImageDraw.Draw(sheet)
        for j, (path, image) in enumerate(thumbs):
            x, y = (j % 3) * 530 + 10, (j // 3) * 700 + 25
            sheet.paste(image, (x, y))
            draw.text((x, y - 18), path.stem, fill='black')
        target = OUT / f'contact_{start//6 + 1}.png'
        sheet.save(target)
        sheets.append(str(target))
    report = dict(
        pdf=str(PDF), pages=doc.page_count, bytes=PDF.stat().st_size,
        words=len(re.findall(r"\b[\w'-]+\b", text)),
        table_pages=table_pages, missing_required=missing, stale_phrases=stale,
        replacement_glyphs=text.count('\ufffd'), question_refs=len(re.findall(r'\?\?', text)),
        contact_sheets=sheets,
    )
(OUT / 'verification.json').write_text(json.dumps(report, indent=2), encoding='utf-8')
print(json.dumps(report, indent=2))
if missing or stale or report['replacement_glyphs'] or report['question_refs']:
    raise SystemExit(1)
