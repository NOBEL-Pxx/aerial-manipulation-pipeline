from pathlib import Path

p = Path('main.tex')
s = p.read_text(encoding='utf-8')
start_marker = r'\textbf{Definition 1 (motion certificate).}'
start = s.index(start_marker)
end_marker = 'The grid asks whether the three are interchangeable or ordered.'
end = s.index(end_marker, start) + len(end_marker)
block = s[start:end]
s = s[:start] + s[end:]
anchor = r'\section{Motion Certificates: Contract, Ledger, and Discharge}'
assert s.count(anchor) == 1
s = s.replace(anchor, anchor + '\n\n' + block, 1)
p.write_text(s, encoding='utf-8')
print('moved_definition', len(block))
