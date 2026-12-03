import re
import zlib
import os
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
pages = len(re.findall(rb"/Type\s*/Page[^s]", bytes(blob)))
print("pages:", pages)
print("size:", os.path.getsize(p))
