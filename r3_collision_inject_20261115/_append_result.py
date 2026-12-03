"""Append a markdown fragment to RESULT.md."""
import sys
from pathlib import Path

HERE = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115")
frag = HERE / sys.argv[1]
target = HERE / "RESULT.md"

text = frag.read_text(encoding="utf-8")
before = target.stat().st_size
with target.open("a", encoding="utf-8") as f:
    f.write("\n\n" + text + "\n")
print("appended", frag.name, before, "->", target.stat().st_size)
