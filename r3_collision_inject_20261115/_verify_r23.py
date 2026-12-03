import pymupdf, re
d = pymupdf.open(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.pdf")
needles = ["0.2084", "1.187", "gap(", "1.200", "0.2404", "37 of the 1,049", "0.067", "0.418", "proj."]
for n in needles:
    pages = [i + 1 for i in range(d.page_count) if n in " ".join(d[i].get_text().split())]
    print(n, pages)
for i in range(d.page_count - 2, d.page_count):
    t = " ".join(d[i].get_text().split())
    print("page", i + 1, "chars", len(t), "::", t[-160:])
