from pathlib import Path

TEX = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.tex')
with open(TEX, encoding='utf-8', newline='') as handle:
    text = handle.read()

start = text.index('Keeping the checker is the branch')
end = text.index('there is nothing to refuse.', start) + len('there is nothing to refuse.')
block = text[start:end]
assert text.count(block) == 1

# remove the block plus the blank line that follows it
seam = block + '\r\n\r\n'
assert text.count(seam) == 1
text = text.replace(seam, '')

# reinsert it just before the bounded-wait paragraph
anchor = 'Bounded wait, re-flown with the barrier'
assert text.count(anchor) == 1
text = text.replace(anchor, block + '\r\n\r\n' + anchor, 1)

with open(TEX, 'w', encoding='utf-8', newline='') as handle:
    handle.write(text)

print('ok; bytes =', TEX.stat().st_size, 'bare LF =', text.count('\n') - text.count('\r\n'))
