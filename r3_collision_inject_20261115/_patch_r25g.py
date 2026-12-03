import pathlib, re
P = pathlib.Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\add_contract.tex')
s = P.read_text(encoding='utf-8')
a = s.index(r'\begin{array}{l}')
b = s.index(r'\end{array}', a)
block = s[a:b]
new = block.replace(r'\qquad\qquad', r'\qquad')
assert new != block
s = s[:a] + new + s[b:]
P.write_text(s, encoding='utf-8')
print('indent reduced')
