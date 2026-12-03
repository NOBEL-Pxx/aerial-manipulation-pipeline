import io

p = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\app_formal.tex"
t = io.open(p, encoding="utf-8").read()

t = t.replace(u"{\\arraystretch}{0.52}", u"{\\arraystretch}{0.48}", 1)

a = (u"Table~\\ref{tab:calib} is out-of-sample evidence for Definition~2's bounds: eight cells "
     u"flown before the rule, none ending in contact, and the worst residual, 3.222\\,mm/s and "
     u"6.639\\,mm, sets $\\varepsilon_v=7$\\,mm/s, $\\varepsilon_p=15$\\,mm.")
b = (u"Table~\\ref{tab:calib} is out-of-sample evidence for Def.~2's bounds: eight cells flown "
     u"before the rule, none in contact; the worst residual, 3.222\\,mm/s and 6.639\\,mm, sets "
     u"$\\varepsilon_v=7$\\,mm/s, $\\varepsilon_p=15$\\,mm.")

if a not in t:
    raise SystemExit("pattern not found")
io.open(p, "w", encoding="utf-8").write(t.replace(a, b, 1))
print("ok")
