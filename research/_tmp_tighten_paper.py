from pathlib import Path

TEX = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.tex')
with open(TEX, encoding='utf-8', newline='') as handle:
    text = handle.read()

pairs = []

pairs.append((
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
 'there is nothing to refuse, and the rule\'s domain ends.',
 'Keeping the checker is the branch the grid does not fly, so it was flown separately, '
 'with a two-tier rule: a leg is released only if its corridor is fully known-free and its '
 'envelope holds no occupied cell, and a refused permit halts rather than disables. On the '
 'visible box it halts 0.877\\,m before the face---24.599\\,m flown, no contact, 122 '
 '\\textsc{clear} of 138 queries. On the invisible box it is indistinguishable from the '
 'disabled gate---450 of 452 \\textsc{clear}, 77.6\\,m flown, 1{,}596 contact frames, '
 '46.7\\,N peak---because the barrier never enters the depth image (Sec.~\\ref{sec:silence}). '
 'The rule converts removal into refusal and buys the visible case; where the sensor returns '
 'nothing there is nothing to refuse.'
))

pairs.append((
 '. Whether it would then have seen the box is the experiment this variant cannot supply.',
 '. The paragraph below flies that case.'
))

pairs.append((
 '\\item \\textbf{Wait, braking, and the run that was never alive.} Bounded wait, flown with the '
 'barrier, ends 0.383\\,m nearer the box than the plain stop. The stop is feasible, not '
 'invariant: $vT+v^2/2a\\approx0.81$--$1.41$\\,m sits well inside 24.9\\,m, but without an '
 'invariant set the same stop half a metre out would not hold.',
 '\\item \\textbf{Wait, braking, and the run that was never alive.} Bounded wait ends 0.383\\,m '
 'nearer the box than the plain stop (Sec.~\\ref{sec:validity}); the stop is feasible, not '
 'invariant: $vT+v^2/2a\\approx0.81$--$1.41$\\,m fits inside 24.9\\,m, but the wait spends '
 'margin and no invariant set is claimed.'
))

pairs.append(('width=0.52\\columnwidth', 'width=0.47\\columnwidth'))
pairs.append(('width=0.39\\columnwidth', 'width=0.35\\columnwidth'))

for old, new in pairs:
    n = text.count(old)
    assert n == 1, (old[:40], n)
    text = text.replace(old, new)

with open(TEX, 'w', encoding='utf-8', newline='') as handle:
    handle.write(text)

print('ok; bytes =', TEX.stat().st_size, 'bare LF =', text.count('\n') - text.count('\r\n'))
