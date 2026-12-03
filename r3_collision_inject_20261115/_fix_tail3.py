import io

p = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.tex"
t = io.open(p, encoding="utf-8").read()

bullet = (u"\\item Two audits that changed the paper's own claims (Secs.~\\ref{sec:audit}--\\ref{sec:journal}): "
          u"a second gate agrees cell for cell on the corridor and disagrees on the ring, which a sweep shows "
          u"to over-approximate rather than fall short; and a re-flight that writes the cells and their labels "
          u"beside each verdict makes the decisions reproducible from their rows.\n")
if bullet not in t:
    raise SystemExit("bullet not found")
t = t.replace(bullet, u"", 1)

t = t.replace(u"[width=0.84\\textwidth,trim=18 0 14 0,clip]",
              u"[width=0.88\\textwidth,trim=18 0 14 0,clip]", 1)

io.open(p, "w", encoding="utf-8").write(t)

p2 = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\app_formal.tex"
t2 = io.open(p2, encoding="utf-8").read()
t2 = t2.replace(u"{\\arraystretch}{0.44}", u"{\\arraystretch}{0.48}", 1)
io.open(p2, "w", encoding="utf-8").write(t2)
print("ok")
