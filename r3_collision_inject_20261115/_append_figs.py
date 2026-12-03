from pathlib import Path

here = Path(__file__).parent
res = here / "RESULT.md"
sec = here / "_figs_section.md"

res.open("a", encoding="utf-8").write(sec.read_text(encoding="utf-8"))
print("RESULT.md ->", f"{res.stat().st_size:,} B")
