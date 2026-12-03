import pathlib, sys
P = pathlib.Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.tex")
t = P.read_text(encoding="utf-8")
old = "the brake reaches $x=0.645$\\,m, 0.178\\,m past the 0.467\\,m of room in front, and the sweep intersects the front wall by 0.378\\,m."
new = "the brake reaches $x=0.645$\\,m, which is 0.378\\,m past the 0.267\\,m of room between the body and the front wall, and the sweep intersects that wall by the same distance."
if t.count(old) != 1:
    sys.exit("count %d" % t.count(old))
t = t.replace(old, new)
P.write_text(t, encoding="utf-8")
print("ok")
