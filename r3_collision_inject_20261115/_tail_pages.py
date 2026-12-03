import pymupdf, sys
doc = pymupdf.open(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.pdf")
for i in range(len(doc) - 3, len(doc)):
    page = doc[i]
    text = page.get_text().strip()
    blocks = page.get_text("blocks")
    lowest = max((b[3] for b in blocks), default=0)
    print(f"page {i+1}: chars={len(text)} lowest_y={lowest:.0f} of {page.rect.height:.0f}")
    print("   head:", text[:90].replace("\n", " "))
    print("   tail:", text[-90:].replace("\n", " "))
