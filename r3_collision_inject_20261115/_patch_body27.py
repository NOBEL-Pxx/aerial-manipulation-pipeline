from pathlib import Path

p = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.tex")
t = p.read_text(encoding="utf-8")

old = ("Over 29{,}719 such\n"
       "segments it leaves the certificate on 0 at $\\epsilon=0$ and on 909 at $\\epsilon=0.208$\\,m---fewer\n"
       "than the 943 frames, because a certificate switch splits a segment and it is then not\n"
       "counted---so the body is certified between samples at $\\epsilon=0$, and the failures at $0.208$\n"
       "are the same margin defect and not a sampling artifact.")
new = ("Over every consecutive pair whose start frame carries a certificate---30{,}991 segments, "
       "1{,}272 of them spanning a certificate switch and each tested against the certificate in "
       "force at the start, since that certificate governs the motion until its successor is "
       "issued---the sweep leaves the certificate on 1 at $\\epsilon=0$ and on 947 at "
       "$\\epsilon=0.208$\\,m. The one at $\\epsilon=0$ is exactly the class the earlier count "
       "dropped: frames 3{,}881--3{,}882, certificate 148 giving way to 149, a 2.2\\,mm step whose "
       "envelope reaches a cell that 148 does not call free and that 149 does. Neither endpoint's "
       "own ball reaches that cell---the nearer of the two is 0.43311\\,m from its centre against a "
       "0.4330\\,m envelope---and the interior of the segment does, by 1.4\\,mm. The certificate in "
       "force was honest about the map it held; the label arrived with the next snapshot, 24 frames "
       "later, and at the interval's end the same cell is free and the frame passes. A contract that "
       "asks for containment at every instant counts that as a failure, and it is counted here "
       "rather than excluded, because the exclusion was the reason the earlier audit found nothing "
       "at $\\epsilon=0$ between samples. Charging the interpolation bound "
       "$e_{\\mathrm{int}}=a_{\\max}\\Delta t^{2}/8$ against the measured accelerations changes one "
       "further decision: at the record's peak 15.2\\,m/s$^2$---the contact transient at frame "
       "3{,}384---$e_{\\mathrm{int}}=0.53$\\,mm and two segments fall, both of them this same cell, "
       "while at the 99th percentile, 1.04\\,m/s$^2$, $e_{\\mathrm{int}}=0.036$\\,mm and the count is "
       "unchanged. The bound is real at the sub-millimetre scale these margins occupy and empty "
       "everywhere else.")
assert t.count(old) == 1, t.count(old)
t = t.replace(old, new)
p.write_text(t, encoding="utf-8")

i = t.find("\\begin{abstract}")
j = t.find("\\end{abstract}")
print(len(t), i, j)
print(t[i:j + 14])
