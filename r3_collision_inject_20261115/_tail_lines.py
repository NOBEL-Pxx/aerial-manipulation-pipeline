import sys
import pypdf

r = pypdf.PdfReader(sys.argv[1] if len(sys.argv) > 1 else "main.pdf")
for i, p in enumerate(r.pages):
    t = p.extract_text() or ""
    if "REFERENCES" in t:
        n = 0
        for ln in [l for l in t.splitlines() if l.strip()]:
            if "REFERENCES" in ln:
                break
            n += 1
        print("page", i + 1, "body lines before REFERENCES:", n)
print("total pages", len(r.pages))
