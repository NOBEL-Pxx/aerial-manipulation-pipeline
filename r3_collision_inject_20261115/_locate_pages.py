import pymupdf, sys
doc = pymupdf.open(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.pdf")
keys = ["Every intervention flown", "The three verdicts", "Metrics: what this paper",
        "What the interventions identify", "A Contract That Can Be Evaluated",
        "Localization and sensing assumptions"]
for k in keys:
    hits = [i+1 for i, p in enumerate(doc) if p.search_for(k)]
    print(k, "->", hits)
print("pages", doc.page_count)
