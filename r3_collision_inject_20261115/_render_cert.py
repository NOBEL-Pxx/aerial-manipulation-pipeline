import pymupdf
doc = pymupdf.open(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.pdf")
for pno in (11, 12):
    page = doc[pno]
    pix = page.get_pixmap(dpi=150)
    out = rf"C:\Users\Administrator\AppData\Local\Temp\pg{pno+1}_cert.png"
    pix.save(out)
    print(out)
    txt = page.get_text()
    for key in ("thirteen of fifteen", "No certified stop", "second implementation", "5.4", "overshoot"):
        if key in txt:
            print(f"  p{pno+1} has: {key}")
