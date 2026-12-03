import io

p = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\app_formal.tex"
t = io.open(p, encoding="utf-8").read()
a = u"is out-of-sample evidence for Def.~2\u2019s bounds:"
b = u"is the out-of-sample evidence for Def.~2:"
if a not in t:
    a = a.replace(u"\u2019", u"'")
    b = b.replace(u"\u2019", u"'")
if a not in t:
    raise SystemExit("pattern not found")
io.open(p, "w", encoding="utf-8").write(t.replace(a, b, 1))
print("ok")
