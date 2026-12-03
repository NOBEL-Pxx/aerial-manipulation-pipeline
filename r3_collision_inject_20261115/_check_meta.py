import re
import sys
from pathlib import Path

pdf = Path(sys.argv[1])
raw = pdf.read_bytes()

# Info dictionary entries live in the trailer / cross-reference section
keys = ["Title", "Author", "Subject", "Keywords", "Creator", "Producer",
        "CreationDate", "ModDate", "CreatorTool"]
print("=== PDF Info entries found in raw bytes ===")
for k in keys:
    hits = re.findall(rb"/" + k.encode() + rb"\s*(\((?:\\.|[^\\)])*\)|<[0-9A-Fa-f\s]*>)", raw)
    if not hits:
        print(f"  /{k:12s} = (absent)")
    else:
        for h in hits[:3]:
            s = h.decode("latin-1", "replace")
            print(f"  /{k:12s} = {s[:120]}")

print()
print("=== Encrypt / Perms ===")
for k in ["Encrypt", "Perms"]:
    n = len(re.findall(rb"/" + k.encode(), raw))
    print(f"  /{k:10s} count = {n}")
