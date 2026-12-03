from pathlib import Path

p = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.tex")
t = p.read_text(encoding="utf-8")

old = ("\\item \\textbf{Both repairs were measured beside the loop, not in it.} The segment test\n"
       "re-reads recorded frames with the certificate in force at each, and the index figures are a\n"
       "Python reread of the same log on the same cell grid, so 5.3\\,ms is what this implementation costs\n"
       "outside the flight loop and not a deadline met inside it; no run here issues a prospective\n"
       "refusal and executes the fallback that follows.")
new = ("\\item \\textbf{Both repairs were measured beside the loop, not in it.} The segment test\n"
       "re-reads recorded frames with the certificate in force at each---every interval, the 1{,}272 "
       "handovers included, but not the 16 certificates that never govern a sampled frame, and its "
       "interpolation bound is the record's own peak rather than a model's---and one failure it "
       "returns is a cell whose free label arrived one snapshot late, so what it establishes is that "
       "the clause holds under the map in force, not that the map is timely. The index figures are a "
       "Python reread of the same log on the same cell grid: the equivalence now covers every frame "
       "that carries a certificate and not a sample of them, but 5.3\\,ms is what this implementation "
       "costs outside the flight loop and not a deadline met inside it. No run here issues a "
       "prospective refusal and executes the fallback that follows.")
assert t.count(old) == 1, t.count(old)
t = t.replace(old, new)

old2 = ("nor is the re-flight of the 37 refusals, of which 33 admit no certified stop where they are issued, "
        "6 of them after room that existed was spent and 27 where no room was ever observed in the preceding 4\\,s;")
new2 = ("nor is the re-flight of the 37 refusals, of which 33 admit no certified stop where they are issued, "
        "6 of them after room that existed was spent and 27 where no room was ever observed in the preceding "
        "4\\,s, and the 1--2\\,mm that keeps those 6 is arithmetic on two faster fixtures rather than a "
        "measurement at their own 0.13\\,m/s;")
assert t.count(old2) == 1, t.count(old2)
t = t.replace(old2, new2)

p.write_text(t, encoding="utf-8")
print("ok", len(t))
