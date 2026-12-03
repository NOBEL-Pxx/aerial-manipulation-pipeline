import pymupdf
for f in ["main_before_supercover.pdf", "main_before.pdf"]:
    d = pymupdf.open(rf"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\{f}")
    p = d[-1]
    blocks = p.get_text("blocks")
    xs = sorted(set(round(b[0]) for b in blocks))
    print(f, "pages", d.page_count, "x-start values", xs[:12])
