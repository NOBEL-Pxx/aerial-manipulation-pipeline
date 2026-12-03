"""把《两级guard结果_2026-11-19.md》排成中文 PDF（A4，雅黑正文字体，含三张图）。"""
import os
import re

from reportlab.lib import colors
from reportlab.lib.enums import TA_LEFT
from reportlab.lib.pagesizes import A4
from reportlab.lib.styles import ParagraphStyle
from reportlab.lib.units import mm
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.platypus import (Image, KeepTogether, PageBreak, Paragraph,
                                SimpleDocTemplate, Spacer, Table, TableStyle)

BASE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(BASE, '两级guard结果_2026-11-19.md')
OUT = os.path.join(BASE, '两级guard结果_2026-11-19.pdf')
FIGDIR = os.path.join(BASE, '..', 'results', 'guarded_fallback_gui_v2_20261119')

pdfmetrics.registerFont(TTFont('CN', r'C:\Windows\Fonts\msyh.ttc', subfontIndex=0))
pdfmetrics.registerFont(TTFont('CNB', r'C:\Windows\Fonts\msyhbd.ttc', subfontIndex=0))

BODY = ParagraphStyle('body', fontName='CN', fontSize=9.6, leading=15.2,
                      alignment=TA_LEFT, spaceBefore=2, spaceAfter=4,
                      wordWrap='CJK', firstLineIndent=0)
H1 = ParagraphStyle('h1', fontName='CNB', fontSize=13.5, leading=20,
                    spaceBefore=10, spaceAfter=5, textColor=colors.HexColor('#1a1a1a'),
                    wordWrap='CJK')
H0 = ParagraphStyle('h0', fontName='CNB', fontSize=17, leading=24,
                    spaceAfter=2, wordWrap='CJK')
META = ParagraphStyle('meta', fontName='CN', fontSize=9, leading=14,
                      textColor=colors.HexColor('#555555'), wordWrap='CJK')
CELL = ParagraphStyle('cell', fontName='CN', fontSize=7.6, leading=10.6,
                      wordWrap='CJK')
CELLH = ParagraphStyle('cellh', parent=CELL, fontName='CNB')
CODE = ParagraphStyle('code', fontName='CN', fontSize=8.2, leading=12.2,
                      wordWrap='CJK', textColor=colors.HexColor('#222222'))
CAP = ParagraphStyle('cap', fontName='CN', fontSize=8, leading=12,
                     textColor=colors.HexColor('#555555'), spaceAfter=8, wordWrap='CJK')


def inline(text):
    text = text.replace('&', '&amp;').replace('<', '&lt;').replace('>', '&gt;')
    text = re.sub(r'\*\*(.+?)\*\*', r'<b>\1</b>', text)
    text = re.sub(r'`(.+?)`', r'<font color="#3a3a3a">\1</font>', text)
    return text


def make_table(rows):
    ncol = max(len(r) for r in rows)
    head = [Paragraph(inline(c.replace('/', ' / ')), CELLH) for c in rows[0]]
    body = [[Paragraph(inline(c.replace('/', ' / ')), CELL) for c in r] for r in rows[1:]]
    data = [head] + body
    total = 170 * mm
    if ncol == 7:
        weights = [1.3, 1.0, 1.2, 1.3, 1.0, 2.0, 2.4]
    elif ncol == 6:
        weights = [1.2, 1.2, 1.2, 1.2, 1.1, 1.4]
    elif ncol == 5:
        weights = [1.6, 1.4, 1.4, 1.3, 1.0]
    elif ncol == 4:
        weights = [1.6, 1.5, 2.0, 1.0]
    elif ncol == 3:
        weights = [1.5, 1.7, 1.6]
    else:
        weights = [1.0] * ncol
    weights = weights[:ncol]

    mins = []
    for c in range(ncol):
        widest = 0.0
        for row in rows:
            cell = row[c] if c < len(row) else ''
            for token in re.split(r'[\s，。；：（）()、,;:|]+', cell):
                if token:
                    widest = max(widest,
                                 pdfmetrics.stringWidth(token, 'CN', 7.6),
                                 pdfmetrics.stringWidth(token, 'CNB', 7.6))
        mins.append(widest + 8)
    if sum(mins) >= total:
        widths = [m * total / sum(mins) for m in mins]
    else:
        extra = total - sum(mins)
        wsum = float(sum(weights))
        widths = [mins[i] + extra * weights[i] / wsum for i in range(ncol)]
    table = Table(data, colWidths=widths, repeatRows=1, hAlign='LEFT')
    table.setStyle(TableStyle([
        ('GRID', (0, 0), (-1, -1), 0.4, colors.HexColor('#b9b9b9')),
        ('BACKGROUND', (0, 0), (-1, 0), colors.HexColor('#efefef')),
        ('VALIGN', (0, 0), (-1, -1), 'MIDDLE'),
        ('LEFTPADDING', (0, 0), (-1, -1), 3),
        ('RIGHTPADDING', (0, 0), (-1, -1), 3),
        ('TOPPADDING', (0, 0), (-1, -1), 2.5),
        ('BOTTOMPADDING', (0, 0), (-1, -1), 2.5),
    ]))
    return table


def parse(md_text):
    story = []
    lines = md_text.splitlines()
    i = 0
    para_buf = []

    def flush():
        if para_buf:
            if first_h1 and para_buf[0].startswith('日期'):
                story.append(Paragraph(inline(' '.join(para_buf)), META))
            else:
                story.append(Paragraph(inline(' '.join(para_buf)), BODY))
            para_buf.clear()

    first_h1 = True
    seen_title = False
    while i < len(lines):
        raw = lines[i]
        line = raw.strip()
        if line.startswith('# ') and not seen_title and line[2:].strip().startswith('两级 guard'):
            seen_title = True
            i += 1
            continue
        if line.startswith('```'):
            flush()
            i += 1
            code = []
            while i < len(lines) and not lines[i].strip().startswith('```'):
                code.append(lines[i].rstrip())
                i += 1
            i += 1
            text = '<br/>'.join(inline(c).replace(' ', '&nbsp;') for c in code)
            block = Table([[Paragraph(text, CODE)]], colWidths=[170 * mm], hAlign='LEFT')
            block.setStyle(TableStyle([
                ('BACKGROUND', (0, 0), (-1, -1), colors.HexColor('#f5f5f5')),
                ('BOX', (0, 0), (-1, -1), 0.4, colors.HexColor('#cccccc')),
                ('LEFTPADDING', (0, 0), (-1, -1), 6),
                ('RIGHTPADDING', (0, 0), (-1, -1), 6),
                ('TOPPADDING', (0, 0), (-1, -1), 5),
                ('BOTTOMPADDING', (0, 0), (-1, -1), 5),
            ]))
            story.append(block)
            story.append(Spacer(1, 5))
            continue
        if line.startswith('|'):
            flush()
            rows = []
            while i < len(lines) and lines[i].strip().startswith('|'):
                cells = [c.strip() for c in lines[i].strip().strip('|').split('|')]
                if not re.match(r'^[-:\s]+$', ''.join(cells)):
                    rows.append(cells)
                i += 1
            if rows:
                block = make_table(rows)
                if len(rows) <= 7:
                    story.append(KeepTogether([block, Spacer(1, 6)]))
                else:
                    story.append(block)
                    story.append(Spacer(1, 6))
            continue
        if line.startswith('## '):
            flush()
            title = line[3:].strip()
            story.append(Paragraph(inline(title), H1))
            first_h1 = False
            i += 1
            continue
        if line.startswith('# '):
            flush()
            story.append(Paragraph(inline(line[2:]), H1))
            i += 1
            continue
        if line.startswith('- '):
            flush()
            story.append(Paragraph(inline(line[2:]), ParagraphStyle(
                'bullet', parent=BODY, leftIndent=10, bulletIndent=2,
                spaceAfter=2)))
            i += 1
            continue
        if not line:
            flush()
            i += 1
            continue
        para_buf.append(line)
        i += 1
    flush()
    return story


def figure(path, caption, width_mm):
    story = []
    pic = Image(path)
    ratio = pic.imageHeight / float(pic.imageWidth)
    pic.drawWidth = width_mm * mm
    pic.drawHeight = width_mm * mm * ratio
    story.append(KeepTogether([pic, Paragraph(inline(caption), CAP)]))
    return story


def main():
    with open(SRC, encoding='utf-8') as handle:
        md = handle.read()
    lines = md.splitlines()
    if lines and lines[0].startswith('# '):
        lines = lines[1:]
    while lines and not lines[0].strip():
        lines = lines[1:]
    meta_lines = []
    while lines and lines[0].strip() and not lines[0].startswith('#'):
        meta_lines.append(lines[0].strip())
        lines = lines[1:]
    md = '\n'.join(lines)

    story = [
        Paragraph('两级 guard（v2）补实验结果', H0),
        Paragraph('The Computation Was Never Wrong · RSS 投稿补实验 · 2026-11-19', META),
        Paragraph(inline(' '.join(meta_lines)), META),
        Spacer(1, 6),
    ]
    story += parse(md)
    story.append(PageBreak())
    story.append(Paragraph('附图', H1))
    story += figure(os.path.join(FIGDIR, 'fig_two_tier_guard.png'),
                    '(a) 已知障碍平面图与 0.877 m 停点、24.6 m 航程；(b) visible 组 138 次查询的 clear/blocked 分布；(c) unseen 组接触窗口与任务超时。', 168)
    story += figure(os.path.join(FIGDIR, 'visual_guarded_hold', 'window_halt_window.png'),
                    'Isaac 视口与控制面板：Inspection STOPPED | halt（会话 visual_guarded_hold，--hold 900；同一套环境变量、同一停机点）。视口为 campus 固定机位，机体不在画面中心。', 148)
    story += figure(os.path.join(FIGDIR, 'visual_guarded_hold', 'window_panel.png'),
                    '面板放大：Inspection STOPPED | halt 与 F8/方向键提示，可与 summary.json 的 halt、0.877 m 净空、0 接触帧相互印证。', 78)

    def footer(canvas_obj, doc_obj):
        canvas_obj.saveState()
        canvas_obj.setFont('CN', 7.5)
        canvas_obj.setFillColor(colors.HexColor('#777777'))
        canvas_obj.drawString(20 * mm, 12 * mm, '两级 guard（v2）补实验结果 · 2026-11-19')
        canvas_obj.drawRightString(A4[0] - 20 * mm, 12 * mm, '%d' % doc_obj.page)
        canvas_obj.restoreState()

    doc = SimpleDocTemplate(OUT, pagesize=A4, leftMargin=20 * mm, rightMargin=20 * mm,
                            topMargin=18 * mm, bottomMargin=18 * mm,
                            title='两级 guard（v2）补实验结果', author='')
    doc.build(story, onFirstPage=footer, onLaterPages=footer)
    print('written', OUT, os.path.getsize(OUT))


if __name__ == '__main__':
    main()
