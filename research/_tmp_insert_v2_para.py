import shutil
from pathlib import Path

ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115')
TEX = ROOT / 'main.tex'
BAK = ROOT / 'main.tex.bak_round12_20261119'

with open(TEX, encoding='utf-8', newline='') as handle:
    text = handle.read()

ANCHOR = ('Waiting cannot manufacture evidence a sensor does not receive, '
          'and this hold moved, so the waits spent margin.\r\n')

NEW = (
    'Keeping the checker is the branch the grid does not fly, so it was flown separately, '
    'with a two-tier rule: a leg is released only if every cell of its corridor is known free '
    'and the occupancy envelope holds no occupied cell; an unknown cell in the corridor, or an '
    'occupied cell in the envelope, withholds the permit, and a withheld permit halts instead of '
    'disabling the checker. On the visible box it halts 0.877\\,m before the face---24.599\\,m '
    'flown, 0 of 3{,}714 polled frames in contact, 138 queries of which 122 \\textsc{clear}, '
    '16 \\textsc{blocked}, none \\textsc{undecidable}. The same rule on the invisible box is '
    'indistinguishable from the disabled gate: 450 of 452 queries read \\textsc{clear}, because '
    'the barrier never enters the depth image to be counted (Sec.~\\ref{sec:silence}), and the run '
    'ends at 77.6\\,m flown with 1{,}596 contact frames and a 46.7\\,N peak. Keeping the checker '
    'converts removal into refusal and buys the visible case; where the sensor returns nothing '
    'there is nothing to refuse, and the rule\'s domain ends---the same premise it cannot supply.'
    '\r\n'
)

assert text.count(ANCHOR) == 1, 'anchor not unique: %d' % text.count(ANCHOR)
assert NEW not in text, 'paragraph already inserted'

if not BAK.exists():
    shutil.copy2(TEX, BAK)
    print('backup:', BAK.name)

text = text.replace(ANCHOR, ANCHOR + '\r\n' + NEW)
with open(TEX, 'w', encoding='utf-8', newline='') as handle:
    handle.write(text)
print('inserted; bytes =', TEX.stat().st_size)
print('CRLF count =', text.count('\r\n'), 'bare LF =', text.count('\n') - text.count('\r\n'))
