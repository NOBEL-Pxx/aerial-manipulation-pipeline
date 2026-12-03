import pymupdf
doc = pymupdf.open(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.pdf")
for n in (10, 11, 12):
    doc[n-1].get_pixmap(dpi=125).save(rf"C:\Users\Administrator\AppData\Local\Temp\v5_p{n}.png")
print(doc.page_count)
