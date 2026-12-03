import pymupdf
doc = pymupdf.open(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.pdf")
for n in (4, 10, 11, 12, 13):
    pix = doc[n-1].get_pixmap(dpi=130)
    out = rf"C:\Users\Administrator\AppData\Local\Temp\v2_p{n}.png"
    pix.save(out)
    print(out)
