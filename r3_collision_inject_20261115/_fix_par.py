import pathlib, sys
P = pathlib.Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.tex")
t = P.read_text(encoding="utf-8")

old1 = "(A) and (B) are written that way now.\nThe quantifier is continuous"
if t.count(old1) != 1:
    sys.exit("old1 count %d" % t.count(old1))
t = t.replace(old1, "(A) and (B) are written that way now.\n\nThe quantifier is continuous")

old2 = "under the assumption stated.\n\n\n\\emph{What the tube"
if t.count(old2) != 1:
    sys.exit("old2 count %d" % t.count(old2))
t = t.replace(old2, "under the assumption stated.\n\n\\emph{What the tube")

P.write_text(t, encoding="utf-8")
print("fixed")
