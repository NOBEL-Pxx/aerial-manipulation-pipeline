"""Read back and render the round-29 paper for delivery verification."""
import json
import re
from pathlib import Path

import pymupdf
from PIL import Image, ImageDraw

ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115')
OUT = ROOT / '_verify_r29'
OUT.mkdir(exist_ok=True)
PDF = ROOT / 'main.pdf'

with pymupdf.open(PDF) as doc:
    pages = [p.get_text('text', sort=True) for p in doc]
    text = '\n'.join(pages)
    normalized = re.sub(r'\s+', ' ', text)
    required = [
        'When Local Safety Checks Do Not Make a System Safe',
        '61.5, 69.6 and 46.9', 'not a demonstrated runtime safety assurance method',
        '1,274 switches', '250 known-free and 155 unknown', '7.35', '19.98',
        'all 823', 'prompt protective-write path', 'six states',
        'physical counterfactual did not confirm',
    ]
    forbidden = [
        'low-speed free-space calibration remains necessary',
        'six were late', 'six are late', '6 of the 33 were late',
        'the six historical late',
        'complete perception--gate decisions nevertheless reach 649.5',
        'predictive form of the clause is defined here and not executed',
        'No run here issues a prospective refusal',
    ]
    missing = [s for s in required if s.lower() not in normalized.lower()]
    stale = [s for s in forbidden if s.lower() in normalized.lower()]
    table_pages = [i + 1 for i, t in enumerate(pages) if 'corrected closed-loop flights' in t.lower()]
    rendered = []
    for i, page in enumerate(doc):
        scale = 2.0 if i + 1 in table_pages or i in (0, 22, doc.page_count - 1) else 0.9
        pix = page.get_pixmap(matrix=pymupdf.Matrix(scale, scale), alpha=False)
        target = OUT / f'page_{i+1:02d}.png'
        pix.save(target)
        rendered.append(target)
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
        table_pages=table_pages, new_claim_pages={s: next((i + 1 for i, t in enumerate(pages) if s in t), None)
                                                   for s in required},
        missing_required=missing, stale_phrases=stale,
        replacement_glyphs=text.count('\ufffd'), question_refs=len(re.findall(r'\?\?', text)),
        contact_sheets=sheets,
    )
(OUT / 'verification.json').write_text(json.dumps(report, indent=2), encoding='utf-8')
print(json.dumps(report, indent=2))
if missing or stale or report['replacement_glyphs'] or report['question_refs']:
    raise SystemExit(1)
