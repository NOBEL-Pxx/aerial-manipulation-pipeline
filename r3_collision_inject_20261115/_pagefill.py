import pymupdf
doc = pymupdf.open(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.pdf")
for i, p in enumerate(doc):
    blocks = p.get_text("blocks")
    ymax = max((b[3] for b in blocks), default=0)
    print(i+1, "chars", len(p.get_text()), "bottom", round(ymax, 1))
pix = doc[11].get_pixmap(dpi=120)
pix.save(r"C:\Users\Administrator\AppData\Local\Temp\v3_p12.png")
