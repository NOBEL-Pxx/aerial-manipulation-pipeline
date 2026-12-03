import pymupdf, re
doc = pymupdf.open(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.pdf")
txt = "\n".join(p.get_text() for p in doc[:11])
print("double-question marks:", txt.count("??"))
for m in re.finditer(r"\?\?", txt):
    print(repr(txt[max(0, m.start()-45):m.end()+15]))
t10 = doc[9].get_text()
for key in ("Definition", "contract of"):
    i = t10.find(key)
    print("---", key, "---")
    print(t10[i-60:i+180] if i >= 0 else "not on p10")
