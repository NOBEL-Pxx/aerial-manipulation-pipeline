from pathlib import Path

p = Path(__file__).resolve().parent / 'main.tex'
lines = p.read_text(encoding='utf-8').split('\n')
# lines are 0-indexed here; file line 104 -> index 103
start, end = 103, 144  # inclusive of file lines 104..144
block = lines[start:end]
assert block[0].startswith(r'\subsection{When can a criterion be falsified?}'), block[0][:60]
assert 'measures both boundaries.' in block[-1], block[-1][-80:]
replacement = r'''\subsection{When can a criterion be falsified?}
\label{sec:formal}

A criterion reads a map, not the world, so it can be \emph{incomplete}---space no sensor has labelled---or \emph{wrong}, space it calls free that is occupied, and the two are disjoint: coverage addresses only the first, so a map may be total and still assert freedom over what is there. Two results follow, stated and proved in App.~\ref{app:formal}: a criterion reading a map cannot falsify that map, whatever verdict set it uses (Prop.~\ref{prop:self}), and three values make absence reportable without making a wrong map safe (Thm.~\ref{thm:three}). Both are statements about what a verdict set can express, not about what a vehicle does; the operational statement is the contract of Sec.~\ref{sec:contract}.'''.split('\n')
new = lines[:start] + replacement + lines[end:]
p.write_text('\n'.join(new), encoding='utf-8')
print('lines', len(lines), '->', len(new))
