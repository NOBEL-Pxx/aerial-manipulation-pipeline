import re
import sys

path = sys.argv[1] if len(sys.argv) > 1 else "main.pdf"

try:
    import fitz  # PyMuPDF
except Exception:
    print("NO_PYMUPDF")
    sys.exit(2)

doc = fitz.open(path)
print("pages:", doc.page_count)

# page geometry (letter = 612 x 792 pt)
for i, page in enumerate(doc):
    r = page.rect
    print(f"  page {i+1}: {r.width:.1f} x {r.height:.1f} pt")

# forbidden markers anywhere
BAD = ["Draft", "DRAFT", "Preprint", "PREPRINT", "Camera-ready",
       "Under review", "UNDER REVIEW", "Submitted to", "Anonymous Authors"]
alltext = "\n".join(p.get_text() for p in doc)
print("\nforbidden markers:")
for b in BAD:
    n = alltext.count(b)
    if n:
        print(f"  FOUND {b!r} x{n}")

# page numbers: look for a short numeric line at the very bottom band
print("\nbottom-band text per page (footer check):")
for i, page in enumerate(doc):
    h = page.rect.height
    footer = page.get_text("text", clip=fitz.Rect(0, h - 45, page.rect.width, h))
    footer = " ".join(footer.split())
    print(f"  page {i+1}: {footer[:80]!r}")

# first page top band: title area wording
top = doc[0].get_text("text", clip=fitz.Rect(0, 40, doc[0].rect.width, 190))
print("\nP1 title band:")
print(" ".join(top.split())[:300])
