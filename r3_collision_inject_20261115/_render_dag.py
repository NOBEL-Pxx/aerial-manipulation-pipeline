import pymupdf
doc = pymupdf.open(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.pdf")
p = doc[7]
clip = pymupdf.Rect(300, 40, 620, 220)
p.get_pixmap(dpi=300, clip=clip).save(r"C:\Users\Administrator\AppData\Local\Temp\fin_dag.png")
print("ok")
