import pymupdf, pathlib
src = pathlib.Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.pdf")
out = pathlib.Path(r"C:\Users\Administrator\AppData\Local\Temp\rev16")
out.mkdir(exist_ok=True)
d = pymupdf.open(src)
for i in range(d.page_count):
    pix = d[i].get_pixmap(dpi=110)
    pix.save(out / f"p{i+1}.png")
print("ok", d.page_count, out)
