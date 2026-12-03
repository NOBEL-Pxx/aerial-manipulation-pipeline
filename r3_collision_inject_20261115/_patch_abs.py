from pathlib import Path
import re

p = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.tex")
t = p.read_text(encoding="utf-8")
i = t.find("\\begin{abstract}")
j = t.find("\\end{abstract}")

new = r"""\begin{abstract}
A runtime safety gate decides whether a vehicle may execute a leg. We ask what that decision is entitled to when its evidence is narrow, stale or absent, and answer by flying one mission repeatedly---same scene, seed and barrier---changing only how the gate is built.

\emph{Evidence.} The deployed gate certifies a 100\,m leg on a 7.971\,m forecast that is flown at 0.251\,m, with 3\,m covered, 78 cells of which 32 are known and none occupied---while an obstacle created at runtime returns no depth, so the map carves 233 of the 539 cells inside it free. Restoring those labels leaves the verdict \textsc{clear}: the false map is a hazard, not this release's cause. On an empty map the criterion returns \textsc{undecidable}, not \textsc{clear}: silence is not a safety claim.

\emph{Containment.} Charged at the body rather than at its centre, the clause fails on 943 of 30{,}636 frames at 43 certificates, and between samples on 947 of 30{,}991 swept segments at a 0.641\,m envelope, although the body itself never leaves its certificate. A certificate also holds only over the snapshot it was issued against: testing the intervals that span a handover, which an earlier count dropped, finds one cell labelled free by the successor snapshot crossed by 1.4\,mm.

\emph{Fallback.} A denial has to show which stop it starts, for every denial: 4 of 37 refused states can still brake into certified space when issued, 33 cannot, and the 6 that had room and spent it hold 1--2\,mm of stopping tolerance, a margin in the model and not in the vehicle. Of the three mechanisms, only the fallback separates a $2\times2\times2$ factorial by outcome: the stopping arms halt before the certified space is exhausted, the disabling arms contact. The predictive form of the clause is defined here and not executed.

The gate's cost moved by representation, not by geometry: 30.2\,ms per certificate rebuild, 0.42\,ms updated in place, 5.3\,ms at its worst frame in replay, at the same verdicts. What survives is narrower than the sample: a gate may not certify space it did not observe, for a duration it does not bound, and may not remove itself when it cannot decide.
\end{abstract}"""

t = t[:i] + new + t[j + len("\\end{abstract}"):]
p.write_text(t, encoding="utf-8")

plain = re.sub(r"\\[a-zA-Z]+\*?(\{[^{}]*\})?", " ", new)
plain = plain.replace("{", " ").replace("}", " ")
print("words approx", len(plain.split()))
