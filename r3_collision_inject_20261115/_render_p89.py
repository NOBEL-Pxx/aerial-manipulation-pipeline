import pymupdf
doc = pymupdf.open(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.pdf")
for n in (8, 9):
    doc[n-1].get_pixmap(dpi=130).save(rf"C:\Users\Administrator\AppData\Local\Temp\fin_p{n}.png")
print("ok", doc.page_count)
