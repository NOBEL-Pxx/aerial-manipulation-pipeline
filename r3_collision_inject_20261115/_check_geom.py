import re
import zlib
import sys

p = sys.argv[1] if len(sys.argv) > 1 else "main.pdf"
b = open(p, "rb").read()

blob = bytearray(b)
for m in re.finditer(rb"stream\r?\n", b):
    s = m.end()
    e = b.find(b"endstream", s)
    if e < 0:
        continue
    try:
        blob += zlib.decompress(b[s:e])
    except Exception:
        pass

boxes = set()
for m in re.finditer(rb"/MediaBox\s*\[([^\]]{0,80})\]", bytes(blob)):
    boxes.add(m.group(1).strip())
print("MediaBox:", sorted(boxes))

cs = set()
for m in re.finditer(rb"/CropBox\s*\[([^\]]{0,80})\]", bytes(blob)):
    cs.add(m.group(1).strip())
print("CropBox:", sorted(cs))

print("pages:", len(re.findall(rb"/Type\s*/Page[^s]", bytes(blob))))

for w in [b"Draft", b"Preprint", b"Camera-ready", b"Under review"]:
    n = bytes(blob).count(w)
    if n:
        print(f"marker {w.decode()} x{n}")
