from pathlib import Path

TEX = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.tex')
with open(TEX, encoding='utf-8', newline='') as handle:
    text = handle.read()

# 1) remove the stray "\" (control-space) paragraph before \clearpage
old = 'one gate audited.\r\n\r\n\\\r\n\r\n\\clearpage'
new = 'one gate audited.\r\n\r\n\\clearpage'
assert text.count(old) == 1, text.count(old)
text = text.replace(old, new)

# 2) compress the closing sentence of the new paragraph
old = ('The rule converts removal into refusal and buys the visible case; where the sensor '
       'returns nothing there is nothing to refuse.')
new = ('Removal gave way to refusal: the visible case is bought, the silent one is still owed.')
assert text.count(old) == 1, text.count(old)
text = text.replace(old, new)

with open(TEX, 'w', encoding='utf-8', newline='') as handle:
    handle.write(text)

print('ok; bytes =', TEX.stat().st_size)
