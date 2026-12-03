import fitz, pathlib, re
p = pathlib.Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.pdf")
d = fitz.open(p)
print("pages", d.page_count, "bytes", p.stat().st_size)
bad = 0
for page in d:
    t = page.get_text()
    if "??" in t:
        bad += 1
        print("page", page.number + 1, "contains ??")
print("pages with ??", bad)
# check the new sentence landed
for i, page in enumerate(d):
    t = page.get_text().replace("\n", " ")
    if "1,084" in t or "1{,}084" in t or "second implementation" in t:
        print("found on page", i + 1, ":", t[t.find("second implementation") - 60:t.find("second implementation") + 220] if "second implementation" in t else "")
